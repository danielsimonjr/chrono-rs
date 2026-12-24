//! Stationary supports participate in contact without receiving velocity updates.
use chrono_rs::{
    fea::{
        Error, Mesh, Projection, RigidMesh, RigidTriangleHistory, StackContacts, SurfaceMaterial,
        SurfaceResistance,
    },
    math::{Quat, Vec3},
};

const DT: f64 = 1. / 128.;
const G: f64 = 8.;
const LAW: SurfaceMaterial = SurfaceMaterial {
    friction: 0.,
    restitution: 0.,
};

#[derive(Clone)]
struct Stack {
    mesh: Mesh,
    bodies: [RigidMesh; 2],
    history: RigidTriangleHistory,
}

impl Stack {
    fn new() -> Self {
        Self::with_anchors(0)
    }

    fn with_anchors(pinned: usize) -> Self {
        let mut mesh = Mesh::new(-G * Vec3::Z);
        mesh.use_lumped_gravity(); // The closed form gives weight to the bar mass too; ChMesh gives it none.
        for (i, offset) in [Vec3::ZERO, Vec3::X * 0.25, Vec3::Y * 0.25]
            .into_iter()
            .enumerate()
        {
            mesh.add_node(offset + Vec3::Z * 0.125, i < pinned).unwrap();
        }
        for i in 0..3 {
            let p = mesh.node(i).unwrap().position;
            let anchor = mesh.add_node(p + Vec3::Z, true).unwrap();
            mesh.add_bar(i, anchor, 0.25, 16., 400., 0.).unwrap();
        }
        let plate = |scale: f64, z: f64| RigidMesh {
            vertices: vec![
                Vec3::new(-1., -1., 0.) * scale,
                Vec3::new(2., -1., 0.) * scale,
                Vec3::new(-1., 2., 0.) * scale,
            ],
            faces: vec![[0, 1, 2]],
            position: z * Vec3::Z,
            rotation: Quat::IDENTITY,
            mass: 8.,
            inertia: Vec3::new(2., 2., 2.),
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
        };
        Self {
            mesh,
            bodies: [plate(2., -3. / 16.), plate(1., 0.)],
            history: RigidTriangleHistory::default(),
        }
    }

    fn step(&mut self, fixed: &[bool]) -> Result<StackContacts, Error> {
        self.mesh.step_rigid_stack_fixed(
            DT,
            &mut self.bodies,
            &[[0, 1, 2]],
            &[
                [3. / 32., 1. / 64.],
                [3. / 32., 1. / 64.],
                [1. / 32., 1. / 128.],
            ],
            &[LAW; 3],
            &[(0, 0x7fff); 3],
            fixed,
            0.,
            Projection::default(),
            &mut self.history,
        )
    }

    fn assert_same_state(&self, other: &Self) {
        assert_eq!(self.bodies, other.bodies);
        assert_eq!(self.mesh.time(), other.mesh.time());
        for i in 0..6 {
            let a = self.mesh.node(i).unwrap();
            let b = other.mesh.node(i).unwrap();
            assert_eq!(
                (a.position, a.velocity, a.load),
                (b.position, b.velocity, b.load)
            );
        }
    }
}

#[test]
fn floor_reaction_balances_moving_plate_and_skin_in_either_registration_order() {
    for floor in 0..2 {
        let mut stack = Stack::new();
        stack.bodies.swap(0, floor);
        let support = stack.bodies[floor].clone();
        let mobile = 1 - floor;
        let fixed = [floor == 0, floor == 1];
        let result = stack.step(&fixed).unwrap();
        assert_eq!(stack.bodies[floor], support);
        assert_eq!(result.pairs.len(), 3);
        assert_eq!(result.surface.rigid.len(), 3);
        assert!(result.surface.rigid.iter().all(|(id, _)| *id == mobile));
        let sign = if floor == 0 { 1. } else { -1. };
        let mut reaction = Vec3::ZERO;
        for pair in result.pairs {
            assert_eq!(pair.bodies, [0, 1]);
            assert_eq!(pair.normal, sign * Vec3::Z);
            reaction += pair.force * sign;
        }
        assert!(reaction.z > 0.);
        // The bars start relaxed. All impulses except the floor reaction
        // cancel when summing over the plate and the three moving nodes.
        let plate = &stack.bodies[mobile];
        let free_fall = -G * DT * Vec3::Z;
        let mut impulse = (plate.velocity - free_fall) * plate.mass;
        for i in 0..3 {
            let node = stack.mesh.node(i).unwrap();
            impulse += (node.velocity - free_fall) * node.mass;
        }
        assert!((impulse - reaction * DT).norm() < 1e-12);
        for _ in 0..3 {
            stack.step(&fixed).unwrap();
            assert_eq!(stack.bodies[floor], support);
        }
    }
}

#[test]
fn fixed_pair_is_omitted_while_upper_plate_supports_skin_directly() {
    let mut stack = Stack::new();
    let original = stack.clone();
    let result = stack.step(&[true, true]).unwrap();
    assert!(result.pairs.is_empty());
    assert_eq!(stack.bodies, original.bodies);
    assert_eq!(result.surface.rigid.len(), 3);
    for (id, hit) in result.surface.rigid {
        assert_eq!(id, 1);
        assert_eq!(hit.normal, Vec3::Z);
        // Each free node receives half of a four-kilogram bar.
        assert!((hit.force - 2. * G * Vec3::Z).norm() < 1e-12);
    }
    for i in 0..3 {
        let node = stack.mesh.node(i).unwrap();
        assert_eq!(node.position, node.reference);
        assert_eq!(node.velocity, Vec3::ZERO);
    }
    assert_eq!(stack.mesh.time(), DT);
}

#[test]
fn invalid_fixed_inputs_preserve_motion_and_retry_with_live_history() {
    let mut stack = Stack::new();
    let flags = [true, false];
    stack.step(&flags).unwrap();
    let mut reference = stack.clone();
    let mut reject = |fixed: &[bool], edit: fn(&mut RigidMesh)| {
        edit(&mut stack.bodies[0]);
        let before = stack.clone();
        assert_eq!(stack.step(fixed), Err(Error::InvalidProjection));
        stack.assert_same_state(&before);
        stack.bodies[0] = reference.bodies[0].clone();
    };
    reject(&[], |_| {});
    reject(&[true], |_| {});
    reject(&[true; 3], |_| {});
    reject(&flags, |body| body.velocity = Vec3::X);
    reject(&flags, |body| body.angular_velocity = Vec3::Y);
    reject(&flags, |body| body.mass = 0.);
    reject(&flags, |body| body.mass = f64::INFINITY);
    reject(&flags, |body| body.inertia.z = -1.);
    reject(&flags, |body| body.inertia.x = 0.);
    let expected = reference.step(&flags).unwrap();
    assert_eq!(stack.step(&flags).unwrap(), expected);
    stack.assert_same_state(&reference);
}

#[test]
fn fixed_support_only_constrains_corners_with_free_weight() {
    for pinned in 1..=3 {
        let mut stack = Stack::with_anchors(pinned);
        let result = stack.step(&[true, true]).unwrap();
        assert!(result.pairs.is_empty());
        assert_eq!(result.surface.rigid.len(), 3 - pinned);
        for (_, hit) in result.surface.rigid {
            assert!((hit.force - 2. * G * Vec3::Z).norm() < 1e-12);
        }
    }
}

#[test]
fn skin_rebound_samples_translating_spin_axis_at_predicted_center() {
    let restitution = 0.5;
    let law = SurfaceMaterial { restitution, ..LAW };
    // For the two y=0 corners, using the incoming center for restitution
    // would put both translation directions exactly at this threshold.
    let threshold = restitution * (0.25 + G * DT);
    for vy in [-2., 2.] {
        let mut stack = Stack::new();
        stack.bodies[0].position = 8. * Vec3::X;
        stack.bodies[1].velocity = Vec3::new(0., vy, 0.25);
        stack.bodies[1].angular_velocity = Vec3::X;
        let result = stack
            .mesh
            .step_rigid_stack_kinematic(
                DT,
                &mut stack.bodies,
                &[[0, 1, 2]],
                &[
                    [3. / 32., 1. / 64.],
                    [3. / 32., 1. / 64.],
                    [1. / 32., 1. / 128.],
                ],
                &[law; 3],
                &[(0, 0x7fff); 3],
                &[true, true],
                threshold,
                Projection::default(),
                &mut stack.history,
            )
            .unwrap();
        assert!(result.pairs.is_empty());
        assert_eq!(result.surface.rigid.len(), 3);

        // At the incoming witness the normal row uses v_z + omega_x*y,
        // while the impact speed uses y - vy*dt and free-fall velocity.
        let outgoing = |y: f64| {
            let row_speed = 0.25 + y;
            let rebound = restitution * (row_speed - vy * DT + G * DT);
            assert_eq!(rebound > threshold, y > 0. || vy < 0.);
            row_speed + if rebound > threshold { rebound } else { 0. }
        };
        for (id, hit) in result.surface.rigid {
            assert_eq!(id, 1);
            let force = 2. * (outgoing(hit.point_a.y) / DT + G);
            assert!((hit.force - force * Vec3::Z).norm() < 1e-12);
        }
        for i in 0..3 {
            let node = stack.mesh.node(i).unwrap();
            let velocity = outgoing(node.reference.y) * Vec3::Z;
            assert!((node.velocity - velocity).norm() < 1e-12);
            assert!((node.position - node.reference - velocity * DT).norm() < 1e-12);
        }
    }
}

fn touching_skins() -> Stack {
    // Translate a copy of the lower triangle so only its first vertex
    // touches the lower interior.
    let mut scene = Stack::new();
    let shift = Vec3::new(1. / 32., 1. / 32., 1. / 16.);
    for i in 0..3 {
        let p = scene.mesh.node(i).unwrap().position + shift;
        scene.mesh.add_node(p, false).unwrap();
    }
    for i in 6..9 {
        let p = scene.mesh.node(i).unwrap().position;
        let anchor = scene.mesh.add_node(p + Vec3::Z, true).unwrap();
        scene.mesh.add_bar(i, anchor, 0.25, 16., 400., 0.).unwrap();
    }
    scene
}

#[test]
fn self_contact_combines_face_compliance_and_ignores_tangent_only() {
    use chrono_rs::fea::SurfaceCompliance;
    let mut scene = touching_skins();
    let load = Vec3::new(2., 0., -8.);
    scene.mesh.set_load(6, load).unwrap();
    let weights = [0.75, 0.125, 0.125];
    // Each free node weighs 2 kg. Common gravity cancels from the
    // relative acceleration, and the bars are initially relaxed.
    let inv_mass = (1. + weights.iter().map(|w| w * w).sum::<f64>()) / 2.;
    let law = SurfaceMaterial {
        friction: 1.,
        ..LAW
    };
    let c = DT * DT / 4.;
    for compliant in [false, true] {
        let normal = if compliant { c } else { 0. };
        let lower = SurfaceCompliance {
            normal,
            tangent: 3. * c,
            damping: 2. * DT,
        };
        let upper = SurfaceCompliance {
            normal: 7. * normal,
            tangent: c,
            damping: DT,
        };
        let mut stack = scene.clone();
        let hits = stack
            .mesh
            .step_rigid_stack_compliant(
                DT,
                &mut stack.bodies,
                &[[0, 1, 2], [6, 7, 8]],
                &[[1. / 32., 1. / 128.]; 4],
                &[law; 4],
                &[Default::default(), Default::default(), lower, upper],
                &[(0, 0), (0, 0), (0, 1), (0, 1)],
                &[true, true],
                0.,
                Projection {
                    stabilization: 1.,
                    ..Default::default()
                },
                &mut stack.history,
            )
            .unwrap();
        assert!(hits.pairs.is_empty() && hits.surface.rigid.is_empty());
        assert_eq!(hits.surface.internal.len(), 1);
        let (hit, force) = hits.surface.internal[0];
        let on_upper = if hit.first[0] == 0 { force } else { -force };

        // The sums 8c and 4c divide by DT * (DT + min damping).
        // With zero normal compliance neither direction softens.
        let (cn, ct) = if compliant { (1., 0.5) } else { (0., 0.) };
        let expected = Vec3::new(-1. / (inv_mass + ct), 0., 4. / (inv_mass + cn));
        assert!((on_upper - expected).norm() < 1e-12);
        let fall = -G * DT * Vec3::Z;
        let velocity = |i| stack.mesh.node(i).unwrap().velocity;
        assert!((velocity(6) - fall - (load + expected) * (DT / 2.)).norm() < 1e-13);
        for (i, w) in weights.into_iter().enumerate() {
            assert!((velocity(i) - fall + expected * (w * DT / 2.)).norm() < 1e-13);
        }
    }
}

#[test]
fn compliance_slots_follow_callback_order_and_only_truncate_on_success() {
    use chrono_rs::fea::SurfaceCompliance;
    let mut scene = Stack::new();
    // Support 0 reaches only corner 1. Support 1 reaches all three.
    // Keep geometry constant and switch supports with the skin mask.
    for v in &mut scene.bodies[0].vertices {
        *v *= 1. / 32.;
    }
    scene.bodies[0].position = 0.25 * Vec3::X;
    let mut history = RigidTriangleHistory::default();
    let mut solve = |mask, dt, normal, stabilization, fail| {
        // Repeat the identical initial state so only history can change
        // the load on each independent 2 kg node.
        let mut stack = scene.clone();
        let mut projection = Projection {
            stabilization,
            ..Default::default()
        };
        if fail {
            projection.solver.omega = f64::NAN;
        }
        let mut laws = [SurfaceCompliance::default(); 3];
        laws[2].normal = normal;
        laws[2].tangent = normal;
        let result = stack.mesh.step_rigid_stack_compliant(
            dt,
            &mut stack.bodies,
            &[[0, 1, 2]],
            &[
                [3. / 32., 1. / 64.],
                [3. / 32., 1. / 64.],
                [1. / 32., 1. / 128.],
            ],
            &[LAW; 3],
            &laws,
            &[(0, 4), (1, 4), (2, mask)],
            &[true; 2],
            0.,
            projection,
            &mut history,
        );
        if fail {
            assert!(result.is_err());
            stack.assert_same_state(&scene);
            return Vec::new();
        }
        let hits = result.unwrap().surface.rigid;
        hits.into_iter()
            .map(|(body, hit)| {
                assert_eq!(body, usize::from(mask == 2));
                if mask == 1 {
                    assert_eq!(hit.point_a.x, 0.25);
                }
                hit.force.z
            })
            .collect::<Vec<_>>()
    };

    // CFM = normal/DT² = 1/2 doubles the inverse mass and halves
    // the support force. Stored terms remain scaled even if dt changes.
    let soft = DT * DT / 2.;
    assert_eq!(solve(2, DT, soft, 1., false), [G; 3]);
    assert!(solve(1, DT, 2. * soft, 1., true).is_empty());
    assert_eq!(solve(2, DT / 2., 0., 1., false), [G; 3]);
    // A new body and corner consume slot zero. The shorter successful
    // call drops slots one and two, which then restart rigid.
    assert_eq!(solve(1, DT, 0., 1., false), [G]);
    assert_eq!(solve(2, DT, 0., 1., false), [G, 2. * G, 2. * G]);
    assert!(solve(0, DT, 0., 1., false).is_empty());
    assert_eq!(solve(2, DT, 0., 1., false), [2. * G; 3]);
    // A settling compliant contact at zero stabilization writes zeros.
    assert_eq!(solve(2, DT, soft, 1., false), [G; 3]);
    assert_eq!(solve(2, DT, soft, 0., false), [2. * G; 3]);
    assert_eq!(solve(2, DT, 0., 1., false), [2. * G; 3]);
}

#[test]
fn skin_cohesion_uses_the_weaker_surface_and_releases_overloaded_corners() {
    let mut scene = Stack::new();
    // Each 2 kg node is pulled upward after compensating for gravity.
    let pulls = [2., 4., 8.];
    for (i, pull) in pulls.into_iter().enumerate() {
        scene.mesh.set_load(i, (2. * G + pull) * Vec3::Z).unwrap();
    }
    let step = |stack: &mut Stack, cohesion: &[f64]| {
        stack.mesh.step_rigid_stack_cohesive(
            DT,
            &mut stack.bodies,
            &[[0, 1, 2]],
            &[
                [3. / 32., 1. / 64.],
                [3. / 32., 1. / 64.],
                [1. / 32., 1. / 128.],
            ],
            &[LAW; 3],
            &[Default::default(); 3],
            cohesion,
            &[(0, 0x7fff); 3],
            &[true; 2],
            0.,
            Projection::default(),
            &mut stack.history,
        )
    };
    let limit = 4. * DT;
    let holding = [-2., -4., 0.];
    for (a, b, forces) in [
        (limit, 3. * limit, holding),
        (3. * limit, limit, holding),
        // Chrono rounds each capacity to f32 before mixing.
        (limit - f64::EPSILON, 3. * limit, holding),
        (0., limit, [0.; 3]),
        (limit, 0., [0.; 3]),
    ] {
        let mut stack = scene.clone();
        let hits = step(&mut stack, &[0., a, b]).unwrap();
        assert_eq!(hits.surface.rigid.len(), 3);
        for (i, (body, hit)) in hits.surface.rigid.into_iter().enumerate() {
            assert_eq!(body, 1);
            let force = forces[i];
            assert_eq!(hit.force, force * Vec3::Z);
            let velocity = (pulls[i] + force) * (DT / 2.);
            assert_eq!(stack.mesh.node(i).unwrap().velocity, velocity * Vec3::Z);
        }
    }

    let valid = [0., limit, limit];
    step(&mut scene, &valid).unwrap();
    let mut reference = scene.clone();
    assert!(step(&mut scene, &valid[..2]).is_err());
    assert!(step(&mut scene, &[limit; 4]).is_err());
    for i in 0..3 {
        for invalid in [-1., f64::NAN, f64::INFINITY, f64::MAX, f64::MIN_POSITIVE] {
            let mut values = valid;
            values[i] = invalid;
            assert!(step(&mut scene, &values).is_err());
            scene.assert_same_state(&reference);
        }
    }
    assert_eq!(
        step(&mut scene, &valid).unwrap(),
        step(&mut reference, &valid).unwrap()
    );
    scene.assert_same_state(&reference);
}

#[test]
fn self_contact_cohesion_uses_both_faces_independently_of_the_rigid_bodies() {
    let mut scene = touching_skins();
    // Relative inverse mass = (1 + 0.75² + 2 * 0.125²) / 2 = 51/64.
    // Pulling the upper vertex by 51/8 N thus needs 4 N of tension.
    scene.mesh.set_load(6, (51. / 8.) * Vec3::Z).unwrap();
    for (lo, hi, tension) in [(5., 6., 4.), (3., 6., 0.), (5., 3., 0.)] {
        let mut stack = scene.clone();
        let hits = stack
            .mesh
            .step_rigid_stack_cohesive(
                DT,
                &mut stack.bodies,
                &[[0, 1, 2], [6, 7, 8]],
                &[[1. / 32., 1. / 128.]; 4],
                &[LAW; 4],
                &[Default::default(); 4],
                &[0., 0., lo * DT, hi * DT],
                &[(0, 0), (0, 0), (0, 1), (0, 1)],
                &[true; 2],
                0.,
                Projection::default(),
                &mut stack.history,
            )
            .unwrap();
        assert_eq!(hits.surface.internal.len(), 1);
        let (hit, force) = hits.surface.internal[0];
        let on_upper = if hit.first[0] == 0 { force } else { -force };
        assert!((on_upper + tension * Vec3::Z).norm() < 1e-12);
    }
}

#[test]
fn compliant_cohesion_closes_envelope_gaps_and_couples_skin_layers() {
    use chrono_rs::fea::SurfaceCompliance;

    let mut scene = touching_skins();
    // Cancel gravity so the signed envelope gap is the only driving term.
    for i in [0, 1, 2, 6, 7, 8] {
        scene.mesh.set_load(i, 2. * G * Vec3::Z).unwrap();
    }
    let solve = |gap: f64, compliant: bool, capacity: f64, upper: Option<f64>| {
        let mut stack = scene.clone();
        let law = |scale: f64, damping: f64| SurfaceCompliance {
            normal: if compliant { scale * DT * DT } else { 0. },
            tangent: scale * DT * DT,
            damping: damping * DT,
        };
        let hits = stack
            .mesh
            .step_rigid_stack_cohesive(
                DT,
                &mut stack.bodies,
                &[[0, 1, 2], [6, 7, 8]],
                &[
                    [3. / 32., 1. / 64.],
                    [3. / 32. - gap, 1. / 64.],
                    [1. / 32., 1. / 128.],
                    [1. / 32., 1. / 128.],
                ],
                &[LAW; 4],
                &[
                    Default::default(),
                    law(0.25, 2.),
                    law(0.75, 1.),
                    law(1.25, 3.),
                ],
                &[0., capacity * DT, 24. * DT, upper.unwrap_or_default() * DT],
                &[
                    (0, 0),
                    (0, 2),
                    (1, 5),
                    (2, if upper.is_some() { 2 } else { 0 }),
                ],
                &[true; 2],
                0.,
                Projection {
                    stabilization: 1.,
                    max_recovery_speed: 2. * DT,
                    ..Default::default()
                },
                &mut stack.history,
            )
            .unwrap();
        assert_eq!(hits.surface.rigid.len(), 3);
        assert_eq!(hits.surface.internal.len(), usize::from(upper.is_some()));
        for (body, hit) in &hits.surface.rigid {
            assert_eq!(*body, 1);
            assert_eq!(hit.distance, gap);
        }
        hits.surface
    };

    // The plate and lower face combine to DT² compliance and DT damping.
    // Together with 1/2 inverse mass this gives unit diagonal. A positive
    // gap requests -gap/(2*DT) = -8*DT, while penetration recovery is
    // capped at +2*DT. Rigid cohesion alone clamps the tensile bias to zero.
    let gap = 1. / 1024.;
    for (distance, compliant, capacity, force) in [
        (gap, false, 16., 0.),
        (gap, true, 16., -8.),
        (gap, true, 4., 0.),
        (gap, true, 0., 0.),
        (-gap, true, 16., 2.),
    ] {
        for (_, hit) in solve(distance, compliant, capacity, None).rigid {
            assert_eq!(hit.force, force * Vec3::Z);
        }
    }

    // Let T be the force on the upper face and w the lower barycentric
    // weights. The three plate equations give F_i = -8 + w_i*T/2.
    // The self-contact has unit compliance term, so eliminating F yields
    // (1 + 1/2 + |w|²/4) T = -4. Only the weaker upper bond can break.
    let weights = [0.75, 0.125, 0.125];
    let bonded = -4. / (1.5 + weights.iter().map(|w| w * w).sum::<f64>() / 4.);
    for (limit, expected) in [(8., bonded), (1., 0.)] {
        let hits = solve(gap, true, 16., Some(limit));
        let (hit, force) = hits.internal[0];
        let on_upper = if hit.first[0] == 0 { force } else { -force };
        assert!((on_upper - expected * Vec3::Z).norm() < 1e-12);
        for ((_, contact), weight) in hits.rigid.iter().zip(weights) {
            let reaction = -8. + weight * expected / 2.;
            assert!((contact.force - reaction * Vec3::Z).norm() < 1e-12);
        }
    }
}

#[test]
fn prescribed_rotation_drives_tip_through_direct_torque_in_both_body_orders() {
    let r = 1. / 16.;
    for floor in 0..2 {
        let tip = 1 - floor;
        let mut scene = Stack::new();
        scene.bodies[0].position = Vec3::ZERO;
        scene.bodies[1].vertices = vec![Vec3::ZERO, Vec3::X + Vec3::Z, Vec3::Y + Vec3::Z];
        scene.bodies[1].position = 2. * r * Vec3::Z;
        scene.bodies.swap(0, floor);
        let run = |axis: Vec3, laws: [SurfaceResistance; 2], sweeps| {
            let mut stack = scene.clone();
            stack.bodies[floor].angular_velocity = 0.5 * axis;
            let mut settings = Projection {
                stabilization: 1.,
                ..Default::default()
            };
            settings.solver.max_iterations = sweeps;
            let hits = stack
                .mesh
                .step_rigid_stack_resistance(
                    DT,
                    &mut stack.bodies,
                    &[],
                    &[[r, r / 8.]; 2],
                    &[LAW; 2],
                    &[Default::default(); 2],
                    &[0.; 2],
                    &laws,
                    &[(0, 1); 2],
                    &[floor == 0, floor == 1],
                    0.,
                    settings,
                    &mut stack.history,
                )
                .unwrap();
            assert_eq!(hits.pairs.len(), 1);
            let pair = hits.pairs[0];
            assert_eq!(pair.bodies, [0, 1]);
            let sign = if floor == 0 { 1. } else { -1. };
            let torque = sign * pair.torque;
            // Frictionless axial loading has no force moment. Only the
            // reported couple can change the isotropic tip's angular speed.
            assert_eq!(stack.bodies[floor].angular_velocity, 0.5 * axis);
            assert!((stack.bodies[tip].angular_velocity - torque * (DT / 2.)).norm() < 1e-12);
            torque
        };

        // Below the torque limit the sticking tip follows the floor.
        // Angular compliance adds in series to the inverse inertia 1/2.
        let spin = SurfaceResistance {
            spinning: 4.,
            ..Default::default()
        };
        assert_eq!(run(Vec3::Z, [spin, Default::default()], 50), Vec3::ZERO);
        assert!((run(Vec3::Z, [spin; 2], 50) - Vec3::Z / DT).norm() < 1e-12);
        let soft = |fraction| SurfaceResistance {
            rolling: 4.,
            spinning: 4.,
            rolling_compliance: DT * DT * fraction,
            spinning_compliance: DT * DT * fraction,
        };
        for axis in [Vec3::Z, -Vec3::X] {
            let torque = run(axis, [soft(0.125), soft(0.375)], 50);
            assert!((torque - axis * (0.5 / DT)).norm() < 1e-12);
        }

        // One PSOR sweep exposes the independent minima. The two
        // tangential force rows add r²/I to the averaged force diagonal.
        let a = SurfaceResistance {
            rolling: 0.25,
            spinning: 1.,
            ..Default::default()
        };
        let b = SurfaceResistance {
            rolling: 1.,
            spinning: 0.5,
            ..Default::default()
        };
        let normal = G * DT / (1. / 8. + 2. * r * r / (3. * 2.));
        for laws in [[a, b], [b, a]] {
            for (axis, mu) in [(Vec3::X, 0.25), (Vec3::Z, 0.5)] {
                // The trial angular impulse is I * 0.5 = 1 N m s.
                let projected = mu * (normal + mu) / (1. + mu * mu);
                assert!((run(axis, laws, 1) - axis * (projected / DT)).norm() < 1e-12);
            }
        }
    }
}

#[test]
fn xyz_contacts_ignore_resistance_but_validate_every_surface_before_advancing() {
    let mut stack = touching_skins();
    stack.bodies[1].angular_velocity = Vec3::Z;
    stack.mesh.set_load(6, -8. * Vec3::Z).unwrap();
    let step = |s: &mut Stack, resistance: &[SurfaceResistance]| {
        s.mesh.step_rigid_stack_resistance(
            DT,
            &mut s.bodies,
            &[[0, 1, 2], [6, 7, 8]],
            &[
                [3. / 32., 1. / 64.],
                [3. / 32., 1. / 64.],
                [1. / 32., 1. / 128.],
                [1. / 32., 1. / 128.],
            ],
            &[SurfaceMaterial {
                friction: 0.5,
                ..LAW
            }; 4],
            &[Default::default(); 4],
            &[0.; 4],
            resistance,
            &[(0, 0x7fff); 4],
            &[true; 2],
            0.,
            Projection::default(),
            &mut s.history,
        )
    };
    let law = SurfaceResistance {
        rolling: 0.1,
        spinning: 0.2,
        rolling_compliance: DT * DT,
        spinning_compliance: DT * DT,
    };
    let mut reference = stack.clone();
    let hits = step(&mut stack, &[law; 4]).unwrap();
    assert_eq!(hits.surface.rigid.len(), 3);
    assert_eq!(hits.surface.internal.len(), 1);
    assert!(hits.pairs.is_empty());
    assert_eq!(
        hits,
        step(&mut reference, &[Default::default(); 4]).unwrap()
    );
    assert!(step(&mut stack, &[law; 3]).is_err());
    assert!(step(&mut stack, &[law; 5]).is_err());
    for i in 0..4 {
        for bad in [-1., f64::NAN, f64::INFINITY, f64::MAX, f64::MIN_POSITIVE] {
            for invalid in [
                SurfaceResistance {
                    rolling: bad,
                    ..law
                },
                SurfaceResistance {
                    spinning: bad,
                    ..law
                },
                SurfaceResistance {
                    rolling_compliance: bad,
                    ..law
                },
                SurfaceResistance {
                    spinning_compliance: bad,
                    ..law
                },
            ] {
                let mut records = [law; 4];
                records[i] = invalid;
                assert!(step(&mut stack, &records).is_err());
            }
        }
    }
    stack.assert_same_state(&reference);
    assert_eq!(
        step(&mut stack, &[law; 4]).unwrap(),
        step(&mut reference, &[Default::default(); 4]).unwrap()
    );
    for i in 0..12 {
        let a = stack.mesh.node(i).unwrap();
        let b = reference.mesh.node(i).unwrap();
        assert_eq!((a.position, a.velocity), (b.position, b.velocity));
    }
}

#[test]
fn tilted_support_keeps_angular_compliance_during_rebound_and_zero_stabilization() {
    use chrono_rs::fea::SurfaceCompliance;

    // Cycle local X,Y,Z to world Y,Z,X. The support normal is now X.
    let orientation = Quat::new(0.5, 0.5, 0.5, 0.5);
    let local_spin = Vec3::new(0.125, 0., 0.25);
    let r = 1. / 16.;
    let compliance = SurfaceCompliance {
        normal: DT * DT / 8.,
        tangent: DT * DT / 8.,
        damping: DT,
    };
    let resistance = SurfaceResistance {
        rolling: 2.,
        spinning: 2.,
        rolling_compliance: DT * DT / 4.,
        spinning_compliance: DT * DT / 2.,
    };

    // The tip approaches along X at 1/8 m/s. Its inverse mass is 1/8.
    // Settling doubles the normal diagonal, zero stabilization clears
    // that term, and rebound instead targets 1/16 m/s separation.
    for (restitution, stabilization, normal_force) in [
        (0., 1., 64.),
        (0., 0., 128.),
        (0.5, 1., 192.),
        (0.5, 0., 192.),
    ] {
        let mut stack = Stack::new();
        let [floor, tip] = &mut stack.bodies;
        floor.position = Vec3::ZERO;
        floor.rotation = orientation;
        floor.angular_velocity = local_spin;
        tip.vertices = vec![Vec3::ZERO, Vec3::X + Vec3::Y, Vec3::X + Vec3::Z];
        tip.position = 2. * r * Vec3::X;
        tip.velocity = -0.125 * Vec3::X;
        let hits = stack
            .mesh
            .step_rigid_stack_resistance(
                DT,
                &mut stack.bodies,
                &[],
                &[[r, r / 8.]; 2],
                &[SurfaceMaterial { restitution, ..LAW }; 2],
                &[compliance; 2],
                &[0.; 2],
                &[resistance; 2],
                &[(0, 1); 2],
                &[true, false],
                0.,
                Projection {
                    stabilization,
                    ..Default::default()
                },
                &mut stack.history,
            )
            .unwrap();
        assert_eq!(hits.pairs.len(), 1);
        let hit = hits.pairs[0];
        assert_eq!(hit.normal, Vec3::X);
        assert!((hit.force - normal_force * Vec3::X).norm() < 1e-12);

        // In world axes the driver spins at 1/4 about X and rolls at
        // 1/8 about Y. The compliance terms 1/2 and 1/4 add to 1/I,
        // using DT in both cases. The axial force has no moment.
        let impulse = Vec3::new(0.25 / (0.5 + 0.5), 0.125 / (0.5 + 0.25), 0.);
        assert!((hit.torque - impulse / DT).norm() < 1e-12);
        let [floor, tip] = &stack.bodies;
        assert!((tip.angular_velocity - impulse / 2.).norm() < 1e-12);
        assert_eq!(floor.angular_velocity, local_spin);
        let expected = orientation * Quat::from_axis_angle(local_spin, local_spin.norm() * DT);
        assert!((floor.rotation.rotate(Vec3::Z) - expected.rotate(Vec3::Z)).norm() < 1e-12);
    }
}
