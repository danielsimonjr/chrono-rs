//! Select mesh contact grouping independently of the force or constraint law.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, HertzMaterial, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};
use MeshContactMode::{Auto, Patch, PerTriangle, Scalar};

const SWEEP: f64 = 1. / 16.;
const DEPTH: f64 = 1. / 32.;
const MODES: [MeshContactMode; 4] = [Auto, Patch, PerTriangle, Scalar];
const SOLVERS: [Solver; 3] = [
    Solver::Psor,
    Solver::BarzilaiBorwein,
    Solver::BarzilaiBorweinContact,
];

fn sheet() -> Body {
    let surface =
        TriangleMesh::from_obj("v -4 -4 0\nv 4 -4 0\nv 4 4 0\nv -4 4 0\nf 1 2 3 4").unwrap();
    let mut plate = Body::new(1., Vec3::ZERO).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    plate.collision_envelope = 0.;
    plate.mesh = Some(CollisionMesh::new(surface).unwrap());
    plate.mesh_sweep_radius = SWEEP;
    plate.fixed = true;
    plate
}

fn sphere(center: Vec3) -> Body {
    let mut ball = Body::new(2., center).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    ball.collision_envelope = 0.;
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
            // A new System takes the Bullet path of ChCollisionSystemBullet.
            assert_eq!(world.mesh_contact_mode, Scalar);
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
                        // Scalar boxes and cylinders use the refresh test below.
                        if mode == Scalar && (probe.cuboid.is_some() || probe.cylinder.is_some()) {
                            continue;
                        }
                        world.mesh_contact_mode = mode;
                        let triangles = matches!(mode, PerTriangle | Scalar)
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
fn scalar_refresh_preserves_the_dispatch_order_at_zero_threshold() {
    // C++ mesh refresh trials 1921 and 2081. With no margins, a lateral
    // displacement of just one float ulp removes one of the two orderings.
    let mut plate = Body::new(1., Vec3::ZERO).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    plate.collision_envelope = 0.;
    plate.fixed = true;
    let face = TriangleMesh::from_obj("v 0 0 0\nv 2 0 0\nv 0 2 0\nf 1 2 3").unwrap();
    plate.mesh = Some(CollisionMesh::new(face).unwrap());
    let block = Body::cuboid(
        2.,
        Vec3::new(0.5, 0.5, 0.2607393060535722),
        Vec3::new(0.5, 0.25, 0.375),
    )
    .unwrap();
    let cylinder =
        Body::cylinder(2., Vec3::new(0.5, 0.5, 0.2709196986639234), 0.1875, 0.5).unwrap();
    for (mut probe, keep_mesh_first, depth) in [
        (block, false, -0.0390625),
        (cylinder, true, -0.03906181454658508),
    ] {
        // mesh-flight.sh uses no envelope and no margin unless the case sets them.
        (
            probe.collision_envelope,
            probe.mesh_box_margin,
            probe.mesh_cylinder_margin,
        ) = (0., 0., 0.);
        probe.orientation = Quat::new(
            0.961845118048074,
            0.12189438920792808,
            0.22440840626909309,
            0.09816615487263644,
        );
        for mesh_first in [false, true] {
            let mut world = System::default();
            let (a, b) = if mesh_first {
                (&plate, &probe)
            } else {
                (&probe, &plate)
            };
            world.add_body(a.clone());
            world.add_body(b.clone());
            world.mesh_contact_mode = Scalar;
            for nsc in [None, Some(Nsc::default())] {
                assert!(world.set_nsc(nsc));
                let hits = world.contacts().unwrap();
                assert_eq!(hits.len(), usize::from(keep_mesh_first == mesh_first));
                if let Some(hit) = hits.first() {
                    assert_eq!((hit.a, hit.b), if mesh_first { (0, 1) } else { (1, 0) });
                    assert_eq!(hit.contact.depth, depth);
                    assert_eq!(hit.contact.effective_radius, 0.1);
                    assert!(hit.contact.normal.z > 0.999);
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
        let (count, radius) = if matches!(mode, PerTriangle | Scalar) {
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
fn grouping_preserves_exactly_representable_mesh_tip_and_sphere_pair() {
    let mut world = System::default();
    world.add_body(sheet());
    let face =
        TriangleMesh::from_obj("v 0 0 0\nv -0.25 0.25 0.5\nv 0.25 0.25 0.5\nf 1 2 3").unwrap();
    let mut tip = Body::new(2., DEPTH * Vec3::Z).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    tip.collision_envelope = 0.;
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
        for mode in [Patch, PerTriangle, Scalar] {
            world.mesh_contact_mode = mode;
            let mut expected = original.clone();
            if nsc && mode == Scalar {
                // Scalar BB dispatch uses the lower ID first for two
                // spheres and Chrono's default ChCollisionInfo radius.
                let (a, b, c) = expected
                    .iter_mut()
                    .find(|(a, b, _)| *a >= 2 && *b >= 2)
                    .unwrap();
                assert_eq!((*a, *b, c.effective_radius), (3, 2, 0.25));
                std::mem::swap(a, b);
                std::mem::swap(&mut c.point_a, &mut c.point_b);
                c.normal = -c.normal;
                c.effective_radius = 0.1;
            }
            assert_eq!(contacts(&mut world), expected);
        }
    }
}

#[test]
fn scalar_sweep_keeps_a_rotated_tip_at_the_rounding_boundary() {
    // C++ box trial 2007. Double precision bounds miss the sheet even
    // though the scalar detector produces a small penetration.
    let face = TriangleMesh::from_obj("v 0 0 0\nv 2 0 0\nv 0 2 0\nf 1 2 3").unwrap();
    let mut plate = Body::new(1., Vec3::ZERO).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    plate.collision_envelope = 0.;
    plate.fixed = true;
    plate.mesh = Some(CollisionMesh::new(face).unwrap());
    plate.mesh_sweep_radius = 0.03125;
    let mut block = Body::cuboid(
        2.,
        Vec3::new(0.5, 0.5, 0.3310518060535722),
        Vec3::new(0.5, 0.25, 0.375),
    )
    .unwrap();
    // mesh-flight.sh uses no envelope and no margin unless the case sets them.
    (block.collision_envelope, block.mesh_box_margin) = (0., 0.);
    block.orientation = Quat::new(
        0.961845118048074,
        0.12189438920792808,
        0.22440840626909309,
        0.09816615487263644,
    );
    let mut world = System::default();
    world.add_body(plate);
    world.add_body(block);
    world.mesh_contact_mode = Scalar;
    let hits = world.contacts().unwrap();
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].contact.depth, -2f64.powi(-25));
}

fn scalar_drop(plate: &Body, body: &Body, reverse: bool, friction: f64) -> (System, usize) {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.mesh_contact_mode = Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    let mut pair = [plate.clone(), body.clone()];
    if reverse {
        pair.reverse();
    }
    for b in pair {
        world.add_body(b);
    }
    (world, usize::from(!reverse))
}

fn seam_floor() -> Body {
    split_floor(0., 2.)
}

fn split_floor(y_min: f64, y_max: f64) -> Body {
    let x = 2. * Vec3::X;
    let low = y_min * Vec3::Y;
    let high = y_max * Vec3::Y;
    let mesh = TriangleMesh::new(
        vec![low, low + x, high, high + x],
        vec![[0, 1, 2], [1, 3, 2]],
    )
    .unwrap();
    let mut plate = Body::new(1., Vec3::ZERO).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    plate.collision_envelope = 0.;
    plate.mesh = Some(CollisionMesh::new(mesh).unwrap());
    plate.mesh_sweep_radius = 1. / 32.;
    plate.fixed = true;

    plate
}

// Box at step 28 of mesh-flight.sh --seam-slide and --seam-friction.
// Compare horizontal momentum transfer and the combined vertical impulse.
#[test]
fn scalar_frictional_box_impact_on_seam() {
    let plate = seam_floor();
    let mut body =
        Body::cuboid(2., Vec3::new(1., 1., 0.28125), Vec3::new(0.5, 0.25, 0.375)).unwrap();
    // mesh-flight.sh uses no envelope and no margin unless the case sets them.
    (body.collision_envelope, body.mesh_box_margin) = (0., 0.);
    body.velocity = Vec3::new(0.25, -0.25, 0.);
    body.inertia = Vec3::new(1., 1., 1.);
    body.collision_envelope = 1. / 64.;
    for (mu, vx, vy, jz) in [
        (
            1. / 32.,
            0.235036932527165,
            -0.234925991333919,
            1.359295598976764,
        ),
        (
            0.5,
            0.023096536113821,
            -0.006799932642544,
            1.345745117526292,
        ),
    ] {
        for reverse in [false, true] {
            let (mut world, id) = scalar_drop(&plate, &body, reverse, mu);
            for _ in 0..28 {
                world.step(1. / 256.).unwrap();
            }
            assert_eq!(world.contacts().unwrap().len(), 2);
            world.step(1. / 256.).unwrap();
            let v = world.body(id).unwrap().velocity;
            assert!((v.x - vx).abs() < 1e-9);
            assert!((v.y - vy).abs() < 1e-9);
            assert!((world.contact_load(id).unwrap().force.z / 256. - jz).abs() < 1e-9);
        }
    }
}

#[test]
fn scalar_compound_seam_admits_both_faces_on_the_same_step() {
    // mesh-flight.sh --seam, scenes 1, 3, 5 and 7. On step 24 the broad
    // phase admits the pair, but neither compound child overlaps yet.
    let plate = seam_floor();
    let block = Body::cuboid(2., Vec3::new(1., 1., 0.28125), Vec3::new(0.5, 0.25, 0.375)).unwrap();
    let cylinder = Body::cylinder(2., Vec3::new(1., 1., 0.34375), 0.1875, 0.5).unwrap();
    for (mut body, expected_impulse, spin) in [
        (block, 1.3386457469961741, -0.002240224809505504),
        (cylinder, 1.3374422063937708, -0.006781508092634459),
    ] {
        body.velocity = Vec3::new(0.25, -0.25, 0.);
        body.inertia = Vec3::new(1., 1., 1.);
        // mesh-flight.sh --seam: envelope 1/64 m and no margin.
        (body.mesh_box_margin, body.mesh_cylinder_margin) = (0., 0.);
        body.collision_envelope = 1. / 64.;
        for reverse in [false, true] {
            let (mut world, id) = scalar_drop(&plate, &body, reverse, 0.);
            for step in 0..=28 {
                let hits = world.contacts().unwrap();
                assert_eq!(hits.len(), if step < 25 { 0 } else { 2 }, "step {step}");
                if step == 25 {
                    // Each triangle contributes a separated witness on its side of x+y=2.
                    let side = |p: Vec3| p.x + p.y - 2.;
                    assert!(side(hits[0].contact.point_a) * side(hits[1].contact.point_a) < 0.);
                    for hit in hits {
                        assert!((hit.contact.depth - 0.013851165771484375).abs() < 1e-8);
                    }
                }
                world.step(1. / 256.).unwrap();
                let impulse = world.contact_load(id).unwrap().force.norm() / 256.;
                let expected = if step == 28 { expected_impulse } else { 0. };
                assert!((impulse - expected).abs() < 1e-9, "step {step}");
            }
            for _ in 29..256 {
                world.step(1. / 256.).unwrap();
            }
            assert!((world.body(id).unwrap().angular_velocity.y - spin).abs() < 1e-9);
        }
    }
}

#[test]
fn scalar_cylinder_drop_matches_chrono_in_both_orders() {
    // mesh-flight.sh, scenes 5 and 7. A tiny impulse difference can
    // switch the support point on the cylinder cap later in the run.
    let face = TriangleMesh::from_obj("v 0 0 0\nv 2 0 0\nv 0 2 0\nf 1 2 3").unwrap();
    let mut plate = Body::new(1., Vec3::ZERO).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    plate.collision_envelope = 0.;
    plate.fixed = true;
    plate.mesh = Some(CollisionMesh::new(face).unwrap());
    plate.mesh_sweep_radius = 1. / 32.;
    let mut body = Body::cylinder(2., Vec3::new(0.5, 0.5, 0.34375), 0.1875, 0.5).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    (body.collision_envelope, body.mesh_cylinder_margin) = (0., 0.);
    body.inertia = Vec3::new(1., 1., 1.);
    body.collision_envelope = 1. / 64.;
    body.velocity = 0.25 * Vec3::X;
    for (reverse, friction, x, z, spin) in [
        (
            false,
            0.,
            0.7499983584725225,
            0.2813814045603544,
            -0.03747360349172946,
        ),
        (
            true,
            0.,
            0.7500031161202688,
            0.2812838933436779,
            0.0029932689957128953,
        ),
        (
            false,
            0.03125,
            0.6041403120255994,
            0.28138480933720483,
            -0.0176936163606433,
        ),
        (
            true,
            0.03125,
            0.6038463136643353,
            0.28127837862305627,
            -0.011050813557615016,
        ),
        (
            false,
            0.5,
            0.5273842061574899,
            0.28142245680774286,
            0.031178962970757083,
        ),
        (
            true,
            0.5,
            0.5274924121357008,
            0.28140222440949675,
            0.0247209045674498,
        ),
    ] {
        let (mut world, id) = scalar_drop(&plate, &body, reverse, friction);
        for step in 0..256 {
            let hits = world.contacts().unwrap();
            assert_eq!(hits.len(), usize::from(step >= 24));
            if step == 24 {
                assert_eq!(hits[0].contact.depth, 0.0175933837890625);
            }
            world.step(1. / 256.).unwrap();
            if step < 28 {
                assert_eq!(world.contact_load(id).unwrap().force, Vec3::ZERO);
            }
        }
        let result = world.body(id).unwrap();
        assert!((result.position.x - x).abs() < 1e-9);
        assert!((result.position.z - z).abs() < 1e-9);
        assert!((result.angular_velocity.y - spin).abs() < 1e-9);
    }
}

// mesh-flight.sh --seam-friction, zero envelope, step 29. Chrono reaches
// the iteration cap and returns the best projected iterate (index 208).
#[test]
fn coupled_box_impact_recovers_best_iterate() {
    let plate = seam_floor();
    let mut body =
        Body::cuboid(2., Vec3::new(1., 1., 0.28125), Vec3::new(0.5, 0.25, 0.375)).unwrap();
    // mesh-flight.sh uses no envelope and no margin unless the case sets them.
    (body.collision_envelope, body.mesh_box_margin) = (0., 0.);
    body.velocity = Vec3::new(0.25, -0.25, 0.);
    body.inertia = Vec3::new(1., 1., 1.);
    for reverse in [false, true] {
        let (mut world, id) = scalar_drop(&plate, &body, reverse, 0.5);
        for _ in 0..30 {
            world.step(1. / 256.).unwrap();
        }
        let stats = world.contact_solve_stats().unwrap();
        assert_eq!(stats.iterations, 300);
        assert!(!stats.converged);
        assert!((stats.relative_residual - 1.1094406364413317e-7).abs() < 1e-15);
        let probe = world.body(id).unwrap();
        assert!((probe.velocity.z - 0.6508565463428652).abs() < 1e-13);
        assert!((probe.angular_velocity.x + 0.17213893613049683).abs() < 1e-13);
        assert!((probe.angular_velocity.y + 0.0953978853804672).abs() < 1e-13);
    }
}

// mesh-restart.sh, friction scene 0, step 251. The normalized quaternion
// has length one ulp below one. Renormalizing it changes the BB iterate.
#[test]
fn coupled_box_restarts_from_exported_world_spin() {
    let mut body = Body::cuboid(
        2.,
        Vec3::new(1.0284029260673968, 0.972768271760944, 0.21939690830744316),
        Vec3::new(0.5, 0.25, 0.375),
    )
    .unwrap();
    // mesh-restart.sh uses no envelope and no margin unless the case sets them.
    (body.collision_envelope, body.mesh_box_margin) = (0., 0.);
    body.orientation = Quat::new(
        0.9999953624205019,
        -0.003044919959650772,
        1.821078280692042e-5,
        5.716901682029434e-5,
    )
    .normalized();
    body.inertia = Vec3::new(1., 1., 1.);
    body.velocity = Vec3::new(
        0.0017935553534394917,
        -0.0503489593896151,
        -0.06146465272097047,
    );
    body.angular_velocity = Vec3::new(
        0.26707741159853804,
        0.009511787910287136,
        7.241146576694569e-6,
    );
    for reverse in [false, true] {
        let (mut world, id) = scalar_drop(&seam_floor(), &body, reverse, 0.5);
        world.step(1. / 256.).unwrap();
        let stats = world.contact_solve_stats().unwrap();
        assert_eq!(stats.iterations, 264);
        assert!(stats.converged);
        let probe = world.body(id).unwrap();
        assert!((probe.velocity.z + 0.0073487111162700005).abs() < 1e-14);
        assert!((probe.angular_velocity.x - 0.28848597949615035).abs() < 1e-14);
    }
}

// Preserve the solver's angular state through a restart immediately after
// impact. Public pose/spin edits must instead take effect on the next step.
#[test]
fn sliding_seam_resumes_retained_spin_until_public_edit() {
    const DT: f64 = 1. / 256.;
    let mut body =
        Body::cuboid(2., Vec3::new(1., 1., 0.28125), Vec3::new(0.5, 0.25, 0.375)).unwrap();
    // mesh-flight.sh uses no envelope and no margin unless the case sets them.
    (body.collision_envelope, body.mesh_box_margin) = (0., 0.);
    body.inertia = Vec3::new(1., 1., 1.);
    body.velocity = Vec3::new(0.25, -0.25, 0.);
    let (mut world, id) = scalar_drop(&seam_floor(), &body, false, 0.5);
    let retained = |bytes: &[u8]| bytes.windows(4).any(|tag| tag == b"QD01");
    assert!(!retained(&world.checkpoint().unwrap()));
    for _ in 0..30 {
        world.step(DT).unwrap();
    }
    let saved = world.checkpoint().unwrap();
    assert!(retained(&saved));
    let mut resumed = System::from_checkpoint(&saved).unwrap();
    assert_eq!(resumed.checkpoint().unwrap(), saved);
    for step in 31..=256 {
        world.step(DT).unwrap();
        resumed.step(DT).unwrap();
        assert_eq!(
            world.checkpoint().unwrap(),
            resumed.checkpoint().unwrap(),
            "step {step}"
        );
        assert_eq!(world.contact_solve_stats(), resumed.contact_solve_stats());
    }

    // Uninterrupted Chrono run, scene 0, after the final step.
    let result = resumed.body(id).unwrap();
    assert_eq!(result.position.z, 0.21877735402409815);
    assert_eq!(result.velocity.z, -0.011942663620680303);
    assert_eq!(result.angular_velocity.x, 0.32314424863369606);

    for edit_spin in [false, true] {
        let mut edited = System::from_checkpoint(&saved).unwrap();
        let probe = edited.body_mut(id).unwrap();
        if edit_spin {
            probe.angular_velocity = Vec3::new(-0.5, 0.75, 0.125);
        } else {
            probe.orientation = Quat::IDENTITY;
        }
        let fresh = edited.checkpoint().unwrap();
        assert!(!retained(&fresh));
        assert_eq!(fresh.windows(4).any(|tag| tag == b"QP01"), edit_spin);
        let mut clean = System::from_checkpoint(&fresh).unwrap();
        edited.step(DT).unwrap();
        clean.step(DT).unwrap();
        assert_eq!(edited.checkpoint().unwrap(), clean.checkpoint().unwrap());
    }
}

fn moving_triangle(position: Vec3) -> Body {
    let vertices = vec![
        Vec3::new(-0.25, -0.125, 0.),
        0.25 * Vec3::Y,
        Vec3::new(0.25, -0.125, 0.),
    ];
    let mesh = TriangleMesh::new(vertices, vec![[0, 1, 2]]).unwrap();
    let mut moving = Body::new(2., position).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    moving.collision_envelope = 0.;
    moving.mesh = Some(CollisionMesh::new(mesh).unwrap());
    moving.mesh_sweep_radius = 1. / 32.;
    moving.inertia = Vec3::new(1., 1., 1.);
    moving.velocity = 0.25 * Vec3::X;
    moving
}

// mesh-drop.sh, mu=0.5. At step 69 a one-ulp change in a witness
// coordinate determines which contacts survive the next step.
#[test]
fn moving_triangle_drop_preserves_order_dependent_scalar_gaps() {
    let mut floor = Body::new(1., Vec3::ZERO).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    floor.collision_envelope = 0.;
    floor.fixed = true;
    let face = TriangleMesh::new(
        vec![Vec3::ZERO, 4. * Vec3::X, 4. * Vec3::Y],
        vec![[0, 1, 2]],
    )
    .unwrap();
    floor.mesh = Some(CollisionMesh::new(face).unwrap());
    floor.mesh_sweep_radius = 1. / 32.;
    let moving = moving_triangle(Vec3::new(0.75, 0.75, 0.125));
    for (reverse, gaps, position, velocity) in [
        (
            false,
            [-8.147209882736206e-6, -7.1283429861068726e-6, 0.],
            Vec3::new(0.7783197163040979, 0.7500003991923565, 0.06250318055544873),
            Vec3::new(
                8.465049367093315e-5,
                4.260518253044162e-5,
                0.0029490805714132047,
            ),
        ),
        (
            true,
            [
                -8.147209882736206e-6,
                -7.126480340957642e-6,
                -1.862645149230957e-9,
            ],
            Vec3::new(0.7783218425145908, 0.7500010211802205, 0.06250814017221518),
            Vec3::new(
                -0.0003559785747299318,
                -0.0005473059424293159,
                0.026710654824094026,
            ),
        ),
    ] {
        let (mut world, id) = scalar_drop(&floor, &moving, reverse, 0.5);
        for step in 0..256 {
            if matches!(step, 29 | 69 | 70) {
                let mut depths: Vec<_> = world
                    .contacts()
                    .unwrap()
                    .iter()
                    .map(|hit| hit.contact.depth)
                    .collect();
                depths.sort_by(f64::total_cmp);
                match step {
                    29 => assert_eq!(depths, [-0.0026145949959754944; 3]),
                    69 => assert_eq!(depths, gaps),
                    _ => assert_eq!(depths.len(), if reverse { 1 } else { 2 }),
                }
            }
            world.step(1. / 256.).unwrap();
        }
        let body = world.body(id).unwrap();
        assert!((body.position - position).norm() < 1e-9);
        assert!((body.velocity - velocity).norm() < 1e-9);
    }
}

// mesh-drop.sh --seam. The second floor child contributes the first two
// witnesses regardless of body order. Their order affects the BB trajectory.
#[test]
fn moving_triangle_on_seam_preserves_child_order_and_friction_response() {
    let moving = moving_triangle(Vec3::new(0.875, 1., 0.125));
    for reverse in [false, true] {
        let (mut world, id) = scalar_drop(&seam_floor(), &moving, reverse, 0.5);
        for _ in 0..29 {
            world.step(1. / 256.).unwrap();
        }
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len(), 3);
        for (hit, (x, y)) in hits.iter().zip([
            (0.9033203125, 1.25),
            (1.1533203125, 0.875),
            (0.6533203125, 0.875),
        ]) {
            let c = hit.contact;
            let floor = if hit.b == id { c.point_a } else { c.point_b };
            assert_eq!(floor, Vec3::new(x, y, 1. / 32.));
            assert_eq!(c.depth, -0.0026145949959754944);
        }
        for _ in 29..256 {
            world.step(1. / 256.).unwrap();
        }
        let body = world.body(id).unwrap();
        let position = Vec3::new(0.9033205999452101, 0.9999998028879219, 0.06249848051814648);
        let velocity = Vec3::new(
            0.0002900636078528589,
            9.617467673565848e-5,
            0.0007688570630840566,
        );
        let spin = Vec3::new(
            -0.003075218980651935,
            0.009280089826936702,
            1.8507699957009516e-7,
        );
        assert!((body.position - position).norm() < 1e-9);
        assert!((body.velocity - velocity).norm() < 1e-9);
        assert!((body.angular_velocity - spin).norm() < 1e-9);
    }
}

fn moving_square(fan: bool) -> Body {
    let mut vertices = vec![
        Vec3::new(-0.25, -0.125, 0.),
        Vec3::new(-0.25, 0.125, 0.),
        Vec3::new(0.25, 0.125, 0.),
        Vec3::new(0.25, -0.125, 0.),
    ];
    let faces = if fan {
        vertices.push(Vec3::ZERO);
        vec![[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]]
    } else {
        vec![[0, 1, 2], [0, 2, 3]]
    };
    let surface = TriangleMesh::new(vertices, faces).unwrap();
    let mut moving = Body::new(2., Vec3::new(0.875, 1., 0.125)).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    moving.collision_envelope = 0.;
    moving.mesh = Some(CollisionMesh::new(surface).unwrap());
    moving.mesh_sweep_radius = 1. / 32.;
    moving.inertia = Vec3::new(1., 1., 1.);
    moving.velocity = 0.25 * Vec3::X;
    moving
}

// mesh-drop.sh --square. A checkpoint must preserve the active child pair
// order before step 154, including when the moving mesh was inserted first.
#[test]
fn square_drop_resumes_with_ordered_compound_contacts() {
    let moving = moving_square(false);
    for (reverse, points, position, velocity, spin) in [
        (
            false,
            vec![
                Vec3::new(0.6533216238021851, 0.875, 0.03124999813735485),
                Vec3::new(0.6533216238021851, 1.125, 0.03125),
                Vec3::new(1.153321623802185, 1.125, 0.03125),
                Vec3::new(1.153321623802185, 0.875, 0.03124999813735485),
            ],
            Vec3::new(0.9033203149218672, 1.0000006450131962, 0.06250255519584634),
            Vec3::new(
                1.883632544539522e-15,
                0.000163602453740855,
                0.0006544098067373144,
            ),
            Vec3::new(
                -0.005235278703416333,
                6.31755605997247e-16,
                1.3097432567730241e-14,
            ),
        ),
        (
            true,
            vec![
                Vec3::new(0.6533183455467224, 0.875, 0.03125),
                Vec3::new(0.6533183455467224, 1.125, 0.03125),
            ],
            Vec3::new(0.9033191079834184, 1.0000000040680863, 0.062490416782596016),
            Vec3::new(
                -0.0006033515740507078,
                -2.8769842753333597e-10,
                -0.004824427761297207,
            ),
            Vec3::new(
                9.203768218817245e-09,
                -0.019301527274091537,
                -1.8430978448826278e-14,
            ),
        ),
    ] {
        let (mut world, id) = scalar_drop(&seam_floor(), &moving, reverse, 0.5);
        for _ in 0..154 {
            world.step(1. / 256.).unwrap();
        }
        let saved = world.checkpoint().unwrap();
        let mut resumed = System::from_checkpoint(&saved).unwrap();
        for sim in [&mut world, &mut resumed] {
            let floor_points: Vec<_> = sim
                .contacts()
                .unwrap()
                .iter()
                .map(|hit| {
                    if hit.b == id {
                        hit.contact.point_a
                    } else {
                        hit.contact.point_b
                    }
                })
                .collect();
            assert_eq!(floor_points, points);
            for _ in 154..256 {
                sim.step(1. / 256.).unwrap();
            }
            let body = sim.body(id).unwrap();
            assert!((body.position - position).norm() < 1e-9);
            assert!((body.velocity - velocity).norm() < 1e-9);
            assert!((body.angular_velocity - spin).norm() < 1e-9);
        }
        assert_eq!(world.checkpoint().unwrap(), resumed.checkpoint().unwrap());
    }
}

// mesh-drop.sh --tilt, moving body first. At step 198 the floor anchors
// stay put while the four plate witnesses move tangentially.
#[test]
fn tilted_plate_restores_displaced_witnesses() {
    let mut plate = moving_square(false);
    plate.orientation = Quat::from_axis_angle(Vec3::Y, 0.08);
    let (mut world, id) = scalar_drop(&seam_floor(), &plate, true, 0.);
    for _ in 0..198 {
        world.step(1. / 256.).unwrap();
    }
    let saved = world.checkpoint().unwrap();
    let mut resumed = System::from_checkpoint(&saved).unwrap();
    for sim in [&mut world, &mut resumed] {
        let hits = sim.contacts().unwrap();
        assert_eq!(hits.len(), 4);
        for (i, hit) in hits.iter().enumerate() {
            let (floor, moving) = if hit.b == id {
                (hit.contact.point_a, hit.contact.point_b)
            } else {
                (hit.contact.point_b, hit.contact.point_a)
            };
            let y = if i % 2 == 0 { 0.875 } else { 1.125 };
            let (x, gap) = if i < 2 {
                (1.3173828125, 0.)
            } else {
                (0.8173828125, -3.725290298461914e-9)
            };
            assert_eq!(floor, Vec3::new(x, y, 1. / 32.));
            assert_eq!(
                moving,
                Vec3::new(x + 0.0009751319885253906, y, 1. / 32. + gap)
            );
            assert_eq!(hit.contact.depth, gap);
        }
        for _ in 198..256 {
            sim.step(1. / 256.).unwrap();
        }
        let body = sim.body(id).unwrap();
        assert!((body.position - Vec3::new(1.125, 1., 0.06235993715031174)).norm() < 1e-9);
        assert!((body.velocity - Vec3::new(0.25, 0., -0.03708835178223821)).norm() < 1e-9);
        assert!((body.angular_velocity - Vec3::Y * -0.004927842871062849).norm() < 1e-9);
        assert!((body.orientation.y + 1.9249495025650057e-5).abs() < 1e-9);
    }
    assert_eq!(world.checkpoint().unwrap(), resumed.checkpoint().unwrap());
}

fn fan_floor() -> Body {
    let (x, y) = (2. * Vec3::X, 2. * Vec3::Y);
    let surface = TriangleMesh::new(
        vec![Vec3::ZERO, x, y, x + y, Vec3::new(1., 1., 0.)],
        vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]],
    )
    .unwrap();
    let mut floor = Body::new(1., Vec3::ZERO).unwrap();
    // mesh-primitive-order.sh uses no envelope and no margin.
    floor.collision_envelope = 0.;
    floor.fixed = true;
    floor.mesh = Some(CollisionMesh::new(surface).unwrap());
    floor.mesh_sweep_radius = 1. / 32.;
    floor
}

// mesh-drop.sh --fan. The shared center belongs to a single floor child
// and follows the three plate vertices in the impact manifold.
#[test]
fn moving_triangle_on_fan_contacts_shared_center_once() {
    let floor = fan_floor();
    let moving = moving_triangle(Vec3::new(0.875, 1., 0.125));
    // The frictionless solve at step 69 still has three rows per hit.
    // A sequential scalar reduction changes C++'s 38 iterations to 34.
    let (mut free, _) = scalar_drop(&floor, &moving, false, 0.);
    for _ in 0..70 {
        free.step(1. / 256.).unwrap();
    }
    assert_eq!(free.contact_solve_stats().unwrap().iterations, 38);
    for reverse in [false, true] {
        let (mut world, id) = scalar_drop(&floor, &moving, reverse, 0.5);
        for _ in 0..29 {
            assert!(world.contacts().unwrap().is_empty());
            world.step(1. / 256.).unwrap();
        }
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len(), 4);
        for (hit, (x, y)) in hits.iter().zip([
            (0.6533203125, 0.875),
            (0.9033203125, 1.25),
            (1.1533203125, 0.875),
            (1., 1.),
        ]) {
            let c = hit.contact;
            let point = if hit.b == id { c.point_a } else { c.point_b };
            assert_eq!(point, Vec3::new(x, y, 1. / 32.));
            assert_eq!(c.depth, -0.0026145949959754944);
        }
        world.step(1. / 256.).unwrap();
        assert_eq!(world.contact_solve_stats().unwrap().iterations, 11);
        assert!((world.body(id).unwrap().velocity.z - 0.6693363189694682).abs() < 1e-9);
        for _ in 30..256 {
            world.step(1. / 256.).unwrap();
        }
        let body = world.body(id).unwrap();
        let position = Vec3::new(0.9033207377285445, 1.0000005118326944, 0.0625013379357341);
        let velocity = Vec3::new(
            0.00011064183914422847,
            0.00013570913069847174,
            0.000_342_298_285_034_328_3,
        );
        let spin = Vec3::new(
            -0.004342692070904191,
            0.003540538759770246,
            7.618114729836491e-13,
        );
        assert!((body.position - position).norm() < 1e-9);
        assert!((body.velocity - velocity).norm() < 1e-9);
        assert!((body.angular_velocity - spin).norm() < 1e-9);
    }
}

// mesh-drop.sh --crossing. On step 209 the departing child is removed
// and the remaining contacts are reported from left to right.
#[test]
fn frictionless_fan_crossing_restores_witness_order() {
    let mut moving = moving_triangle(Vec3::new(0.5, 1., 0.125));
    moving.velocity = Vec3::X;
    for reverse in [false, true] {
        let (mut world, id) = scalar_drop(&fan_floor(), &moving, reverse, 0.);
        for _ in 0..209 {
            world.step(1. / 256.).unwrap();
        }
        let saved = world.checkpoint().unwrap();
        let mut resumed = System::from_checkpoint(&saved).unwrap();
        for sim in [&mut world, &mut resumed] {
            let hits = sim.contacts().unwrap();
            assert_eq!(hits.len(), 2);
            for (hit, x) in hits.iter().zip([1.066403865814209, 1.566403865814209]) {
                let point = Vec3::new(x, 0.8750013113021851, 1. / 32.);
                assert_eq!(hit.contact.point_a, point);
                assert_eq!(hit.contact.point_b, point);
                assert_eq!(hit.contact.depth, 0.);
            }
            for _ in 209..256 {
                sim.step(1. / 256.).unwrap();
            }
            let body = sim.body(id).unwrap();
            let position = Vec3::new(1.4999960383552693, 1.0000020618777403, 0.062499998606270944);
            let velocity = Vec3::new(
                0.9999915519450885,
                4.4082015082977215e-6,
                0.03496821713758898,
            );
            let spin = Vec3::new(
                -0.004218419381120417,
                9.536_743_181_657_23e-7,
                -2.844462158099138e-7,
            );
            assert!((body.position - position).norm() < 1e-9);
            assert!((body.velocity - velocity).norm() < 1e-9);
            assert!((body.angular_velocity - spin).norm() < 1e-9);
            assert!(
                (body.orientation.vector()
                    - Vec3::new(
                        -1.7667573418433037e-9,
                        1.2939026422514062e-9,
                        -1.5052964950234582e-8
                    ))
                .norm()
                    < 1e-9
            );
            assert!((body.orientation.w - 1.).abs() < 1e-9);
        }
        assert_eq!(world.checkpoint().unwrap(), resumed.checkpoint().unwrap());
    }
}

fn crossing_plate(fan: bool) -> Body {
    let mut plate = moving_square(fan);
    plate.position.x = 0.5;
    plate.velocity = Vec3::X;
    plate
}

fn check_plate_contacts(sim: &mut System, id: usize, points: &[(f64, f64, f64)]) {
    let hits = sim.contacts().unwrap();
    assert_eq!(hits.len(), points.len());
    for (hit, &(x, y, gap)) in hits.iter().zip(points) {
        let c = hit.contact;
        let (floor, moving) = if hit.b == id {
            (c.point_a, c.point_b)
        } else {
            (c.point_b, c.point_a)
        };
        assert_eq!(floor, Vec3::new(x, y, 1. / 32.));
        assert_eq!(moving, Vec3::new(x, y, 1. / 32. + gap));
        assert_eq!(c.depth, gap);
    }
}

// mesh-drop.sh --plate-crossing. Restart before step 209 and check which
// compound witnesses are reported first after the plate clears the center.
#[test]
fn frictionless_plate_crossing_restores_compound_witness_order() {
    let plate = crossing_plate(false);
    for reverse in [false, true] {
        let (mut world, id) = scalar_drop(&fan_floor(), &plate, reverse, 0.);
        for _ in 0..209 {
            world.step(1. / 256.).unwrap();
        }
        let saved = world.checkpoint().unwrap();
        let mut resumed = System::from_checkpoint(&saved).unwrap();
        let (left, left_gap, right_gap) = if reverse {
            (
                1.0742133855819702,
                -1.2129545211791992e-5,
                -1.862645149230957e-9,
            )
        } else {
            (1.0742149353027344, -3.048032522201538e-5, 0.)
        };
        let right = left + 0.5;
        let mut points = [
            (left, 0.875, left_gap),
            (right, 0.875, right_gap),
            (right, 1.125, right_gap),
            (left, 1.125, left_gap),
        ];
        if reverse {
            points.swap(2, 3);
        }
        let (position, velocity, spin, qy) = if reverse {
            (
                Vec3::new(1.4999915105521662, 1., 0.06250000131471173),
                Vec3::new(0.999982145030602, 0., 0.03832054138183609),
                0.,
                1.5319200302618144e-9,
            )
        } else {
            (
                Vec3::new(1.4999937660848546, 1., 0.06235700401217193),
                Vec3::new(0.9999864891519814, 0., -0.03746330462823862),
                0.003424216122908646,
                1.337721258621174e-5,
            )
        };
        for sim in [&mut world, &mut resumed] {
            for _ in 209..211 {
                sim.step(1. / 256.).unwrap();
            }
            check_plate_contacts(sim, id, &points);
            for _ in 211..256 {
                sim.step(1. / 256.).unwrap();
            }
            let body = sim.body(id).unwrap();
            assert!((body.position - position).norm() < 1e-9);
            assert!((body.velocity - velocity).norm() < 1e-9);
            assert!((body.angular_velocity - Vec3::Y * spin).norm() < 1e-9);
            assert!((body.orientation.y - qy).abs() < 1e-9);
        }
        assert_eq!(world.checkpoint().unwrap(), resumed.checkpoint().unwrap());
    }
}

// mesh-drop.sh --double-fan. Three pairs of children leave the dispatcher
// together at step 209. The five surviving witnesses include the plate center.
#[test]
fn four_face_plate_restarts_before_simultaneous_removals() {
    let plate = crossing_plate(true);
    for reverse in [false, true] {
        let (mut world, id) = scalar_drop(&fan_floor(), &plate, reverse, 0.);
        for _ in 0..209 {
            world.step(1. / 256.).unwrap();
        }
        let mut resumed = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        let near_zero = -3.725290298461914e-9;
        let points = if reverse {
            let (x, y) = (1.3164012432098389, 1.000001072883606);
            let gap = -7.662922143936157e-6;
            [
                (x - 0.25, y - 0.125, gap),
                (x + 0.25, y - 0.125, near_zero),
                (x + 0.25, y + 0.125, near_zero),
                (x, y, -3.8333237171173096e-6),
                (x - 0.25, y + 0.125, gap),
            ]
        } else {
            let x = 1.3163939714431763;
            let gap = -4.860386252403259e-5;
            [
                (x + 0.25, 0.875, gap),
                (x - 0.25, 0.875, near_zero),
                (x, 1., -2.4303793907165527e-5),
                (x + 0.25, 1.125, gap),
                (x - 0.25, 1.125, near_zero),
            ]
        };
        for sim in [&mut world, &mut resumed] {
            check_plate_contacts(sim, id, &points);
            sim.step(1. / 256.).unwrap();
            assert_eq!(
                sim.contact_solve_stats().unwrap().iterations,
                if reverse { 13 } else { 10 }
            );
            for _ in 210..256 {
                sim.step(1. / 256.).unwrap();
            }
        }
        assert_eq!(world.checkpoint().unwrap(), resumed.checkpoint().unwrap());
        let body = world.body(id).unwrap();
        let (position, velocity, spin) = if reverse {
            (
                Vec3::new(1.4999918528881973, 1.0000019238930609, 0.06251048928666747),
                Vec3::new(
                    0.9999830328741637,
                    4.742576498529187e-6,
                    0.007293552910959185,
                ),
                Vec3::new(
                    0.006175093399543807,
                    0.004603475514782312,
                    -8.309152861767558e-7,
                ),
            )
        } else {
            (
                Vec3::new(1.4999793893365962, 1., 0.06250573355122148),
                Vec3::new(0.9999548612394218, 0., 0.004289939189122828),
                Vec3::Y * 0.005419437432910395,
            )
        };
        assert!((body.position - position).norm() < 1e-9);
        assert!((body.velocity - velocity).norm() < 1e-9);
        assert!((body.angular_velocity - spin).norm() < 1e-9);
    }
}

// mesh-drop.sh --tilted-fan. Both insertion orders first touch at one
// corner, then yield distinct angular velocities after repeated impacts.
#[test]
fn tilted_four_face_plate_first_corner_and_final_motion() {
    let mut plate = crossing_plate(true);
    plate.orientation = Quat::from_axis_angle(Vec3::Y, 0.08) * Quat::from_axis_angle(Vec3::X, 0.12);
    for reverse in [false, true] {
        let (mut world, id) = scalar_drop(&fan_floor(), &plate, reverse, 0.);
        for _ in 0..19 {
            assert!(world.contacts().unwrap().is_empty());
            world.step(1. / 256.).unwrap();
        }
        check_plate_contacts(
            &mut world,
            id,
            &[(
                0.8222233653068542,
                0.8758988976478577,
                -0.0008356943726539612,
            )],
        );
        world.step(1. / 256.).unwrap();
        assert_eq!(world.contact_solve_stats().unwrap().iterations, 2);
        assert!((world.body(id).unwrap().velocity.z - 0.08324835279172815).abs() < 1e-9);
        for _ in 20..256 {
            world.step(1. / 256.).unwrap();
        }
        let body = world.body(id).unwrap();
        let (height, vz, spin, attitude) = if reverse {
            (
                0.06841525625705011,
                0.15834233650268859,
                Vec3::new(0.5342373250206365, 0.19424794507516702, 0.),
                Vec3::new(
                    0.014670522291303624,
                    0.0045206721789224965,
                    0.0019374580818650473,
                ),
            )
        } else {
            (
                0.06932287793006604,
                0.10497561950897194,
                Vec3::new(0.5378503495723677, 0.22762375967781365, 0.),
                Vec3::new(
                    0.014000001674646103,
                    0.006815617707518096,
                    0.002121520434931834,
                ),
            )
        };
        assert!((body.position - Vec3::new(1.5, 1., height)).norm() < 1e-9);
        assert!((body.velocity - Vec3::new(1., 0., vz)).norm() < 1e-9);
        assert!((body.angular_velocity - spin).norm() < 1e-9);
        assert!((body.orientation.vector() - attitude).norm() < 1e-9);
    }
}

// mesh-drop.sh --edge-crossing. All four plate corners overhang the
// narrow floor, so the first contacts are edge intersections.
#[test]
fn frictional_edge_crossing_preserves_witness_order_and_motion() {
    let floor = split_floor(0.9375, 1.0625);
    let plate = crossing_plate(false);
    for reverse in [false, true] {
        let (mut world, id) = scalar_drop(&floor, &plate, reverse, 0.5);
        for _ in 0..29 {
            assert!(world.contacts().unwrap().is_empty());
            world.step(1. / 256.).unwrap();
        }
        let gap = -0.0026145949959754944;
        let mut points = [
            (0.86328125, 1.0625, gap),
            (0.86328125, 0.9375, gap),
            (0.36328125, 1.0625, gap),
            (0.36328125, 0.9375, gap),
        ];
        if reverse {
            points.swap(1, 2);
        }
        check_plate_contacts(&mut world, id, &points);
        world.step(1. / 256.).unwrap();
        assert_eq!(world.contact_solve_stats().unwrap().iterations, 8);
        let impact_velocity = Vec3::new(0.07242172241217529, 0., 0.7055471801756492);
        assert!((world.body(id).unwrap().velocity - impact_velocity).norm() < 1e-9);
        for _ in 30..256 {
            world.step(1. / 256.).unwrap();
        }
        let (position, velocity, spin) = if reverse {
            (
                Vec3::new(0.6237484491302333, 0.9999990975453777, 0.06249828396758744),
                Vec3::new(0., -0.00021995198374207843, -0.00043990423903355214),
                0.007038462952001636 * Vec3::X,
            )
        } else {
            (
                Vec3::new(0.6237491554277648, 1.0000000029677008, 0.06250559473328489),
                Vec3::new(
                    6.282186072586793e-5,
                    -3.408803770918318e-5,
                    0.002293040009222836,
                ),
                Vec3::new(
                    0.0010910034170756298,
                    0.0020100659398003175,
                    -8.566136437230897e-9,
                ),
            )
        };
        let body = world.body(id).unwrap();
        assert!((body.position - position).norm() < 1e-9);
        assert!((body.velocity - velocity).norm() < 1e-9);
        assert!((body.angular_velocity - spin).norm() < 1e-9);
    }
}

// mesh-drop.sh --bare-envelope. The C++ plate loses support after step 52
// with friction, despite four contacts on the previous step.
#[test]
fn unswept_strip_restarts_at_the_last_frictional_contact() {
    let mut floor = split_floor(0.9375, 1.0625);
    let mut plate = crossing_plate(false);
    for body in [&mut floor, &mut plate] {
        body.mesh_sweep_radius = 0.;
        body.collision_envelope = 1. / 128.;
    }
    for reverse in [false, true] {
        let (mut world, id) = scalar_drop(&floor, &plate, reverse, 0.5);
        for step in 0..52 {
            assert_eq!(
                world.contacts().unwrap().len(),
                if step < 38 { 0 } else { 4 }
            );
            world.step(1. / 256.).unwrap();
        }
        let mut resumed = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        for step in 52..256 {
            assert_eq!(
                resumed.contacts().unwrap().len(),
                if step == 52 { 4 } else { 0 }
            );
            resumed.step(1. / 256.).unwrap();
            world.step(1. / 256.).unwrap();
        }
        assert_eq!(world.checkpoint().unwrap(), resumed.checkpoint().unwrap());
        assert!((world.body(id).unwrap().position.z + 3.102809683144083).abs() < 1e-12);
    }
}

// mesh-drop.sh --parallel-crossing. The projected lower-left vertex
// falls just outside the floor at a different step in each body order.
#[test]
fn parallel_plate_does_not_retain_a_vertex_beyond_the_floor() {
    let floor = split_floor(0.875, 1.125);
    let plate = crossing_plate(false);
    for (reverse, step, count, iterations) in [(false, 83, 1, 2), (true, 85, 4, 32)] {
        let (mut world, id) = scalar_drop(&floor, &plate, reverse, 0.);
        for _ in 0..step {
            world.step(1. / 256.).unwrap();
        }
        let x = world.body(id).unwrap().position.x - 0.25;
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len(), count);
        assert!(hits.iter().all(|hit| {
            let p = hit.contact.point_a;
            p.x != x || p.y != 0.875
        }));
        world.step(1. / 256.).unwrap();
        assert_eq!(world.contact_solve_stats().unwrap().iterations, iterations);
    }
}

fn independent_floor_drop(moving_first: bool, upper_x: f64) -> System {
    let x = 2. * Vec3::X;
    let y = 2. * Vec3::Y;
    let floor = |vertices| {
        let mut body = seam_floor();
        let mesh = TriangleMesh::new(vertices, vec![[0, 1, 2]]).unwrap();
        body.mesh = Some(CollisionMesh::new(mesh).unwrap());
        body
    };
    let mut world = System::new(-9.81 * Vec3::Z);
    world.mesh_contact_mode = Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    let mut bodies = [
        floor(vec![Vec3::ZERO, x, y]),
        floor(vec![x, upper_x * Vec3::X + y, y]),
        moving_triangle(Vec3::new(0.875, 1., 0.125)),
    ];
    if moving_first {
        bodies.rotate_right(1);
    }
    for body in bodies {
        world.add_body(body);
    }
    world
}

// mesh-drop.sh --offset-floor. At step 248 the upper floor center is
// closer, but the lower triangle still occupies the first dispatch slot.
#[test]
fn offset_floor_retains_dispatch_order_after_passing_the_midpoint() {
    let mut world = independent_floor_drop(false, 2.25);
    for _ in 0..248 {
        world.step(1. / 256.).unwrap();
    }
    assert!(world.body(2).unwrap().position.x > 1.0625);
    let saved = world.checkpoint().unwrap();
    let mut restored = System::from_checkpoint(&saved).unwrap();
    assert!(restored.step(-1.).is_err());
    for sim in [&mut world, &mut restored] {
        let ids: Vec<_> = sim.contacts().unwrap().iter().map(|hit| hit.b).collect();
        assert_eq!(ids, [0, 1, 1]);
        assert_eq!(sim.checkpoint().unwrap(), saved);
        sim.step(1. / 256.).unwrap();
        assert_eq!(sim.contact_solve_stats().unwrap().iterations, 14);
    }
    assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
}

// mesh-drop.sh --split-floor. The seam belongs to both fixed bodies.
#[test]
fn scalar_floor_pairs_follow_insertion_order_across_a_checkpoint() {
    for moving_first in [false, true] {
        let mut world = independent_floor_drop(moving_first, 2.);
        for _ in 0..29 {
            world.step(1. / 256.).unwrap();
        }
        let mut restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        for sim in [&mut world, &mut restored] {
            let ids: Vec<_> = sim
                .contacts()
                .unwrap()
                .iter()
                .map(|hit| if moving_first { hit.a } else { hit.b })
                .collect();
            if moving_first {
                assert_eq!(ids, [1, 1, 1, 2, 2, 2, 2]);
            } else {
                assert_eq!(ids, [1, 1, 1, 1, 0, 0, 0]);
            }
            sim.step(1. / 256.).unwrap();
        }
        assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
    }
}

// mesh-drop.sh --fan-bodies-crossing, floor first and zero friction.
#[test]
fn independent_fan_keeps_tree_order_through_deferred_pair_removal() {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.mesh_contact_mode = Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    let (x, y) = (2. * Vec3::X, 2. * Vec3::Y);
    let corners = [Vec3::ZERO, x, x + y, y, Vec3::ZERO];
    for edge in corners.windows(2) {
        let mut floor = seam_floor();
        let vertices = vec![edge[0], edge[1], Vec3::X + Vec3::Y];
        let mesh = TriangleMesh::new(vertices, vec![[0, 1, 2]]).unwrap();
        floor.mesh = Some(CollisionMesh::new(mesh).unwrap());
        world.add_body(floor);
    }
    let mut moving = moving_triangle(Vec3::new(0.5, 1., 0.125));
    moving.velocity = Vec3::X;
    world.add_body(moving);
    for step in 0..=236 {
        if matches!(step, 12 | 222) {
            let saved = world.checkpoint().unwrap();
            world = System::from_checkpoint(&saved).unwrap();
            assert!(world.step(-1.).is_err());
            world.contacts().unwrap();
            assert_eq!(world.checkpoint().unwrap(), saved);
        }
        let expected: &[usize] = match step {
            64 => &[3, 3, 3, 3, 0, 0, 0, 2],
            222 => &[0, 1, 1, 1],
            236 => &[1, 1],
            _ => &[],
        };
        if !expected.is_empty() {
            let ids: Vec<_> = world.contacts().unwrap().iter().map(|hit| hit.b).collect();
            assert_eq!(ids, expected, "step {step}");
        }
        world.step(1. / 256.).unwrap();
    }
}

// mesh-drop.sh --dual-split. Two movers share each floor ID, so sorting
// by the floor alone would interleave the movers' contacts.
#[test]
fn shared_floor_dispatch_keeps_each_movers_pairs_together() {
    let mut world = independent_floor_drop(false, 2.);
    world.body_mut(2).unwrap().position = Vec3::new(0.5, 1.375, 0.125);
    world.add_body(moving_triangle(Vec3::new(1.25, 0.625, 0.125)));
    for step in 0..=64 {
        if matches!(step, 24 | 30) {
            world = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        }
        if matches!(step, 29 | 64) {
            let pairs: Vec<_> = world
                .contacts()
                .unwrap()
                .iter()
                .map(|hit| (hit.a, hit.b))
                .collect();
            assert_eq!(
                pairs,
                [
                    (2, 0),
                    (2, 0),
                    (2, 0),
                    (2, 1),
                    (2, 1),
                    (2, 1),
                    (2, 1),
                    (3, 0),
                    (3, 0),
                    (3, 0),
                    (3, 1),
                    (3, 1),
                    (3, 1),
                    (3, 1),
                ]
            );
        }
        world.step(1. / 256.).unwrap();
        if step == 29 {
            assert_eq!(world.contact_solve_stats().unwrap().iterations, 22);
        }
    }
}

// mesh-drop.sh --impact-spin. Rounding the free-flight spin back to
// 0.5 changes the frictional impact from 43 BB iterations to 46.
#[test]
fn opposing_mesh_spin_survives_flight_and_restart_before_impact() {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.5,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    let mut lower = moving_triangle(-Vec3::Z / 16.);
    let points = vec![
        Vec3::new(-0.5, -0.25, 0.),
        Vec3::new(0.5, -0.25, 0.),
        0.5 * Vec3::Y,
    ];
    let face = TriangleMesh::new(points, vec![[0, 1, 2]]).unwrap();
    lower.mesh = Some(CollisionMesh::new(face).unwrap());
    lower.velocity = 0.375 * Vec3::Z;
    lower.angular_velocity = 0.5 * Vec3::Z;
    let mut upper = moving_triangle(Vec3::Z / 16.);
    upper.velocity = -lower.velocity;
    upper.angular_velocity = -lower.angular_velocity;
    world.add_body(lower);
    world.add_body(upper);
    let dt = 1. / 256.;
    world.step(dt).unwrap();
    assert_eq!(
        world.body(0).unwrap().angular_velocity.z,
        0.49999999999999994
    );
    for _ in 1..22 {
        world.step(dt).unwrap();
    }
    let mut restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    for sim in [&mut world, &mut restored] {
        assert_eq!(sim.contacts().unwrap().len(), 3);
        sim.step(dt).unwrap();
        assert_eq!(sim.contact_solve_stats().unwrap().iterations, 43);
        assert_eq!(
            sim.body(0).unwrap().velocity,
            -sim.body(1).unwrap().velocity
        );
    }
    assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
}

fn upward(size: f64, fixed: bool) -> Body {
    let mut body = moving_triangle(Vec3::ZERO);
    body.velocity = Vec3::ZERO;
    body.fixed = fixed;
    let points = vec![
        Vec3::new(-size, -0.5 * size, 0.),
        Vec3::new(size, -0.5 * size, 0.),
        size * Vec3::Y,
    ];
    let face = TriangleMesh::new(points, vec![[0, 1, 2]]).unwrap();
    body.mesh = Some(CollisionMesh::new(face).unwrap());
    body
}

fn triangle_stack(gravity: Vec3, bottom_fixed: bool) -> (System, [Body; 3]) {
    let mut world = System::new(gravity);
    world.mesh_contact_mode = Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    let mut mid = upward(0.5, false);
    mid.position = 0.09375 * Vec3::Z;
    mid.velocity = -0.375 * Vec3::Z;
    let mut top = moving_triangle(2. * mid.position);
    top.velocity = 2. * mid.velocity;
    (world, [upward(1., bottom_fixed), mid, top])
}

// mesh-drop.sh --stack. Both interfaces carry load at step 22, but
// Bullet allocated their dispatch slots during free flight at step 1.
#[test]
fn three_triangle_stack_restores_both_interfaces_before_impact() {
    let dt = 1. / 256.;
    for reverse in [false, true] {
        let (mut world, mut stack) = triangle_stack(Vec3::ZERO, true);
        if reverse {
            stack.reverse();
        }
        for body in stack {
            world.add_body(body);
        }
        for _ in 0..10 {
            world.step(dt).unwrap();
        }
        let saved = world.checkpoint().unwrap();
        let mut restored = System::from_checkpoint(&saved).unwrap();
        for sim in [&mut world, &mut restored] {
            for _ in 10..22 {
                sim.step(dt).unwrap();
            }
            let id = |i: usize| if reverse { 2 - i } else { i };
            let pairs: Vec<_> = sim
                .contacts()
                .unwrap()
                .iter()
                .map(|h| (id(h.a), id(h.b)))
                .collect();
            let upper = if reverse { (1, 2) } else { (2, 1) };
            let lower = if reverse { (0, 1) } else { (1, 0) };
            assert_eq!(pairs, [upper, upper, upper, lower, lower, lower]);
            sim.step(dt).unwrap();
            assert_eq!(sim.contact_solve_stats().unwrap().iterations, 10);
            for (i, impulse) in [-3.75, 1.25, 2.5].into_iter().enumerate() {
                let actual = sim.contact_load(id(i)).unwrap().force * dt;
                assert!((actual - impulse * Vec3::Z).norm() < 1e-9);
            }
        }
        assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
    }
}

// mesh-drop.sh --trio-floor, top first. Removing the top pair moves
// the floor pair to the first slot. The returning pair goes at the end.
#[test]
fn three_movers_rejoin_in_cache_order_after_separation() {
    let (mut world, stack) = triangle_stack(-9.81 * Vec3::Z, false);
    for body in stack.into_iter().rev() {
        world.add_body(body);
    }
    let mut floor = upward(2., true);
    floor.position = -0.09375 * Vec3::Z;
    world.add_body(floor);
    for step in 0..=137 {
        if matches!(step, 45 | 125) {
            world = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        }
        if matches!(step, 22 | 137) {
            let contacts = world.contacts().unwrap();
            let ids: Vec<_> = contacts.iter().map(|hit| hit.b).collect();
            assert!(contacts.iter().all(|hit| hit.a == hit.b + 1));
            if step == 22 {
                assert_eq!(ids, [0, 0, 0, 1, 1, 1, 2, 2, 2]);
            } else {
                assert_eq!(ids, [2, 2, 2, 1, 1, 1, 0, 0, 0]);
            }
        }
        world.step(1. / 256.).unwrap();
    }
}

// mesh-drop.sh --plates. Two upper corners lie on the lower diagonal.
// Each contributes to two child manifolds, in dispatcher order.
#[test]
fn opposing_plates_keep_both_seam_witnesses_in_dispatch_order() {
    let mut upper = moving_square(false);
    upper.position = Vec3::Z / 16.;
    upper.velocity = -0.375 * Vec3::Z;
    let mut lower = upper.clone();
    lower.position = -upper.position;
    lower.velocity = -upper.velocity;
    let points = vec![
        Vec3::new(-0.5, -0.25, 0.),
        Vec3::new(0.5, -0.25, 0.),
        Vec3::new(-0.5, 0.25, 0.),
        Vec3::new(0.5, 0.25, 0.),
    ];
    let surface = TriangleMesh::new(points, vec![[0, 1, 2], [1, 3, 2]]).unwrap();
    lower.mesh = Some(CollisionMesh::new(surface).unwrap());
    let a = (0.25, -0.125);
    let b = (-0.25, 0.125);
    let c = (0.25, 0.125);
    let d = (-0.25, -0.125);
    for (reverse, expected) in [(false, [a, a, b, c, d, b]), (true, [a, b, c, a, d, b])] {
        let (mut world, _) = scalar_drop(&lower, &upper, reverse, 0.5);
        world.gravity = Vec3::ZERO;
        for _ in 0..22 {
            world.step(1. / 256.).unwrap();
        }
        let mut restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        for sim in [&mut world, &mut restored] {
            let points: Vec<_> = sim
                .contacts()
                .unwrap()
                .iter()
                .map(|hit| {
                    let p = hit.contact.point_a;
                    (p.x, p.y)
                })
                .collect();
            assert_eq!(points, expected);
            sim.step(1. / 256.).unwrap();
            assert_eq!(sim.contact_solve_stats().unwrap().iterations, 2);
        }
        assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
    }
}

fn mixed_stack(gravity: Vec3, height: f64) -> System {
    let (mut world, [mut floor, mid, mut top]) = triangle_stack(gravity, true);
    top.position.z = height;
    let vertices = vec![
        Vec3::new(-1.25, -0.625, 0.),
        Vec3::new(1.25, -0.625, 0.),
        Vec3::new(-1.25, 0.625, 0.),
        Vec3::new(1.25, 0.625, 0.),
    ];
    let mesh = TriangleMesh::new(vertices, vec![[0, 1, 2], [1, 3, 2]]).unwrap();
    floor.mesh = Some(CollisionMesh::new(mesh).unwrap());
    for body in [floor, mid, top] {
        world.add_body(body);
    }
    world
}

// mesh-drop.sh --mixed. The upper pair has an empty manifold before
// either child of the split floor is active. Its slot must survive flight.
#[test]
fn split_floor_dispatch_follows_the_earlier_moving_pair() {
    let mut world = mixed_stack(Vec3::ZERO, 0.1875);
    let dt = 1. / 256.;
    for _ in 0..10 {
        world.step(dt).unwrap();
    }
    assert!(world.contacts().unwrap().is_empty());
    let saved = world.checkpoint().unwrap();
    let mut restored = System::from_checkpoint(&saved).unwrap();
    for sim in [&mut world, &mut restored] {
        for _ in 10..22 {
            sim.step(dt).unwrap();
        }
        let pair_ids = |s: &mut System| {
            s.contacts()
                .unwrap()
                .iter()
                .map(|h| h.b)
                .collect::<Vec<_>>()
        };
        assert_eq!(pair_ids(sim), [1, 1, 1, 0, 0, 0, 0]);
        sim.step(dt).unwrap();
        assert_eq!(sim.contact_solve_stats().unwrap().iterations, 60);
        assert_eq!(pair_ids(sim), [1, 0, 0]);
    }
    assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
}

// mesh-drop.sh --mixed-late-gravity. The floor already has two child
// manifolds when the upper pair is allocated. Releasing them changes
// dispatch order without changing the order of the broadphase proxies.
#[test]
fn delayed_impact_follows_floor_until_child_manifolds_are_released() {
    let mut world = mixed_stack(-9.81 * Vec3::Z, 0.5);
    for step in 0..=159 {
        if matches!(step, 45 | 132) {
            world = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        }
        if matches!(step, 54 | 159) {
            let ids: Vec<_> = world.contacts().unwrap().iter().map(|h| h.b).collect();
            if step == 54 {
                assert_eq!(ids, [0, 0, 0, 1, 1, 1]);
            } else {
                assert_eq!(ids, [1, 0, 0]);
            }
        }
        world.step(1. / 256.).unwrap();
    }
}

// mesh-drop.sh --interleaved. The floor's second child is allocated
// after the moving pair, while the first child is still active.
#[test]
fn moving_pair_keeps_its_slot_between_two_floor_faces_after_restart() {
    let mut world = mixed_stack(-9.81 * Vec3::Z, 0.5);
    let vertices = vec![
        -2. * Vec3::X,
        Vec3::new(1.5, -2., 0.),
        Vec3::new(1.5, 2., 0.),
        2. * Vec3::X,
    ];
    let mesh = TriangleMesh::new(vertices, vec![[0, 1, 2], [1, 3, 2]]).unwrap();
    world.body_mut(0).unwrap().mesh = Some(CollisionMesh::new(mesh).unwrap());
    for id in [1, 2] {
        world.body_mut(id).unwrap().velocity.x = 5.;
    }
    let dt = 1. / 256.;
    for _ in 0..50 {
        world.step(dt).unwrap();
    }
    let saved = world.checkpoint().unwrap();
    let mut restored = System::from_checkpoint(&saved).unwrap();
    for sim in [&mut world, &mut restored] {
        for _ in 50..54 {
            sim.step(dt).unwrap();
        }
        let ids: Vec<_> = sim.contacts().unwrap().iter().map(|h| h.b).collect();
        assert_eq!(ids, [0, 0, 1, 1, 1, 0]);
        sim.step(dt).unwrap();
        let impulse = sim.contact_load(1).unwrap().force.z * dt;
        assert!((impulse - 0.09349540710456328).abs() < 1e-10);
    }
    assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
}

fn fan_stack() -> System {
    let mut world = mixed_stack(-9.81 * Vec3::Z, 0.1875);
    let vertices = vec![
        Vec3::new(-1.25, -0.625, 0.),
        Vec3::new(1.25, -0.625, 0.),
        Vec3::new(-1.25, 0.625, 0.),
        Vec3::new(1.25, 0.625, 0.),
        Vec3::ZERO,
    ];
    let faces = vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]];
    let surface = TriangleMesh::new(vertices, faces).unwrap();
    world.body_mut(0).unwrap().mesh = Some(CollisionMesh::new(surface).unwrap());
    world
}

// mesh-drop.sh --fan-stack. Four child manifolds plus the upper pair
// survive the checkpoint at step 14 even though it has no witnesses.
#[test]
fn four_face_floor_reallocates_children_around_a_moving_pair() {
    let mut world = fan_stack();
    let dt = 1. / 256.;
    for _ in 0..13 {
        world.step(dt).unwrap();
    }
    let corners: Vec<_> = world
        .contacts()
        .unwrap()
        .iter()
        .map(|h| {
            let p = h.contact.point_b;
            (p.x, p.y)
        })
        .collect();
    assert_eq!(
        corners,
        [
            (0.5, -0.25),
            (-0.5, -0.25),
            (0., 0.5),
            (-0.5, -0.25),
            (0.5, -0.25)
        ]
    );
    world.step(dt).unwrap();
    let saved = world.checkpoint().unwrap();
    let mut restored = System::from_checkpoint(&saved).unwrap();
    for sim in [&mut world, &mut restored] {
        for expected in [
            &[][..],
            &[1, 1, 1],
            &[0, 0, 0, 0, 0],
            &[1, 1, 1, 0],
            &[1, 1, 1, 0, 0],
        ] {
            let pairs: Vec<_> = sim.contacts().unwrap().iter().map(|h| h.b).collect();
            assert_eq!(pairs, expected);
            sim.step(dt).unwrap();
        }
    }
    assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
}

// mesh-drop.sh --plate-stack. Chrono replaces the eight lower manifolds
// with two upper ones at step 15. The lower faces rejoin behind them.
#[test]
fn plate_stack_restores_order_across_compound_pair_replacement() {
    let mut world = fan_stack();
    let vertices = vec![
        Vec3::new(-0.5, -0.25, 0.),
        Vec3::new(-0.5, 0.25, 0.),
        Vec3::new(0.5, 0.25, 0.),
        Vec3::new(0.5, -0.25, 0.),
    ];
    let plate = TriangleMesh::new(vertices, vec![[0, 2, 1], [0, 3, 2]]).unwrap();
    world.body_mut(1).unwrap().mesh = Some(CollisionMesh::new(plate).unwrap());
    let dt = 1. / 256.;
    for _ in 0..14 {
        world.step(dt).unwrap();
    }
    let mut restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    let witnesses = |sim: &mut System| {
        sim.contacts()
            .unwrap()
            .iter()
            .map(|h| {
                let p = h.contact.point_b;
                (h.b, p.x, p.y)
            })
            .collect::<Vec<_>>()
    };
    let left = (1, -0.25, -0.125);
    let right = (1, 0.25, -0.125);
    let tip = (1, 0., 0.25);
    for sim in [&mut world, &mut restored] {
        sim.step(dt).unwrap();
        assert_eq!(witnesses(sim), [left, right, left, tip]);
        sim.step(dt).unwrap();
        sim.step(dt).unwrap();
        assert_eq!(
            witnesses(sim),
            [
                right,
                left,
                (0, 0.5, -0.25),
                (0, 0.5, -0.25),
                (0, -0.5, -0.25),
                (0, -0.5, -0.25),
            ]
        );
        sim.step(dt).unwrap();
    }
    assert_eq!(world.checkpoint().unwrap(), restored.checkpoint().unwrap());
}

// mesh-drop.sh --dual-append-late, floor first, no friction. The original
// mover has already struck both floors before the second mover is added.
#[test]
fn appended_triangle_replays_the_first_shared_solve_and_final_motion() {
    let mut world = independent_floor_drop(false, 2.);
    world.body_mut(2).unwrap().position = Vec3::new(0.5, 1.375, 0.125);
    let dt = 1. / 256.;
    for _ in 0..32 {
        world.step(dt).unwrap();
    }
    world.add_body(moving_triangle(Vec3::new(1.25, 0.625, 0.15625)));
    let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    for step in 0..256 {
        if step == 35 {
            let pairs: Vec<_> = replay
                .contacts()
                .unwrap()
                .iter()
                .map(|h| (h.a, h.b))
                .collect();
            assert_eq!(
                pairs,
                [
                    [(2, 1); 4].as_slice(),
                    &[(2, 0); 3],
                    &[(3, 0); 3],
                    &[(3, 1); 4],
                ]
                .concat()
            );
        }
        world.step(dt).unwrap();
        replay.step(dt).unwrap();
        if step == 35 {
            assert_eq!(replay.contact_solve_stats().unwrap().iterations, 29);
        }
    }
    assert_eq!(replay.checkpoint().unwrap(), world.checkpoint().unwrap());
    for (id, expected) in [
        (
            2,
            Vec3::new(0.7812462517977269, 1.374996251797728, 0.06250003316234085),
        ),
        (
            3,
            Vec3::new(1.4999961306045255, 0.6249961306045269, 0.06249999746235765),
        ),
    ] {
        assert!((replay.body(id).unwrap().position - expected).norm() < 1e-14);
    }
}

// mesh-drop.sh --trio-append, floor first and no friction. The new
// triangle strikes the middle one before all three interfaces engage.
#[test]
fn appended_triangle_hits_a_moving_stack_after_restart() {
    let (mut world, [base, middle, top]) = triangle_stack(-9.81 * Vec3::Z, false);
    let mut floor = upward(2., true);
    floor.position = -0.09375 * Vec3::Z;
    for body in [floor, base, middle] {
        world.add_body(body);
    }
    let dt = 1. / 256.;
    for _ in 0..32 {
        world.step(dt).unwrap();
    }
    world.add_body(top);
    let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    for step in 0..256 {
        if step == 13 || step == 135 {
            let pairs: Vec<_> = replay
                .contacts()
                .unwrap()
                .iter()
                .map(|h| (h.a, h.b))
                .collect();
            if step == 13 {
                assert_eq!(pairs, [(3, 2); 3]);
            } else {
                assert_eq!(pairs, [[(2, 1); 3], [(1, 0); 3], [(3, 2); 3]].concat());
            }
        }
        world.step(dt).unwrap();
        replay.step(dt).unwrap();
        if step == 13 {
            assert_eq!(replay.contact_solve_stats().unwrap().iterations, 2);
            assert_eq!(replay.body(2).unwrap().velocity.z, -1.0194705104831463);
            assert_eq!(replay.body(3).unwrap().velocity.z, -0.18033438682520592);
        } else if step == 135 {
            assert_eq!(replay.contact_solve_stats().unwrap().iterations, 40);
        }
    }
    assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
    for (id, z) in [
        (1, -0.031_473_007_930_802_38),
        (2, 0.031248972684435286),
        (3, 0.0949558781548406),
    ] {
        assert_eq!(world.body(id).unwrap().position.z, z);
    }
}

// mesh-drop.sh --stack-append-spin, floor first and no friction. Contact
// below the new mesh must not interrupt its free-flight spin update.
#[test]
fn appended_spinning_mesh_keeps_its_rate_during_a_floor_solve() {
    let (mut world, [floor, mut middle, mut top]) = triangle_stack(-9.81 * Vec3::Z, true);
    middle.angular_velocity = 0.5 * Vec3::Z;
    top.angular_velocity = -0.5 * Vec3::Z;
    world.add_body(floor);
    world.add_body(middle);
    let dt = 1. / 256.;
    for _ in 0..32 {
        world.step(dt).unwrap();
    }
    world.add_body(top);
    let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    for step in 0..256 {
        world.step(dt).unwrap();
        replay.step(dt).unwrap();
        if step == 0 {
            assert_eq!(replay.contact_solve_stats().unwrap().iterations, 4);
            assert_eq!(
                replay.body(2).unwrap().angular_velocity.z,
                -0.49999999999999994
            );
        } else if step == 16 {
            assert_eq!(replay.contact_solve_stats().unwrap().iterations, 46);
        }
    }
    assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
    assert_eq!(replay.body(1).unwrap().position.z, 0.06249239402095847);
    assert_eq!(replay.body(2).unwrap().position.z, 0.14009237926796142);
}

// Rebuild the shared reference with src/tests/rust/mesh-primitive-order.sh.
#[test]
fn scalar_fan_witnesses_follow_bullet_tree_order() {
    let rows: Vec<_> = include_str!("mesh-primitive-order.csv")
        .lines()
        .skip(1)
        .map(|row| row.split(',').collect::<Vec<_>>())
        .collect();
    assert_eq!(rows.len(), 32);
    for group in rows.as_chunks::<4>().0 {
        let cylinder = group[0][0] == "cylinder";
        let offset = group[0][1] == "1";
        let reverse = group[0][2] == "1";
        let center = Vec3::new(if offset { 17. / 32. } else { 0.5 }, 0.5, 0.);
        let surface = TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y, center],
            vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]],
        )
        .unwrap();
        let mut floor = Body::new(1., Vec3::ZERO).unwrap();
        // mesh-primitive-order.sh uses no envelope and no margin.
        floor.collision_envelope = 0.;
        floor.fixed = true;
        floor.mesh = Some(CollisionMesh::new(surface).unwrap());
        floor.mesh_sweep_radius = 1. / 32.;
        let half = if cylinder { 0.25 } else { 0.1875 };
        let pos = Vec3::new(0.5, 0.5, half + 1. / 32. - 1. / 512.);
        let shape = if cylinder {
            Body::cylinder(2., pos, 0.1875, 0.5)
        } else {
            Body::cuboid(2., pos, Vec3::new(0.5, 0.25, 0.375))
        }
        .unwrap();
        // mesh-primitive-order.sh uses no envelope and no margin.
        let mut shape = shape;
        (
            shape.collision_envelope,
            shape.mesh_box_margin,
            shape.mesh_cylinder_margin,
        ) = (0., 0., 0.);
        let mut world = System::new(Vec3::ZERO);
        world.mesh_contact_mode = Scalar;
        world.joint_solver = Solver::BarzilaiBorweinContact;
        assert!(world.set_nsc(Some(Nsc::default())));
        for body in if reverse {
            [shape, floor]
        } else {
            [floor, shape]
        } {
            world.add_body(body);
        }
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len(), 4);
        let order = if offset { [1, 3, 2, 0] } else { [3, 2, 1, 0] };
        for (i, (row, h)) in group.iter().zip(hits).enumerate() {
            assert_eq!(&row[..3], &group[0][..3]);
            assert_eq!(row[3].parse::<usize>().unwrap(), i);
            for stage in &row[4..7] {
                assert_eq!(stage.parse::<usize>().unwrap(), order[i]);
            }
            let c = h.contact;
            let [a, b, n] = [c.point_a, c.point_b, c.normal];
            let observed = [c.depth, a.x, a.y, a.z, b.x, b.y, b.z, n.x, n.y, n.z];
            assert_eq!(row.len(), 8 + observed.len());
            for (value, expected) in observed.into_iter().zip(&row[8..]) {
                assert!(
                    (value - expected.parse::<f64>().unwrap()).abs() < 1e-14,
                    "{row:?}: {value} vs {expected}"
                );
            }
        }
    }
}
