//! Prescribed support motion in coupled rigid and XYZ contact.
use chrono_rs::{
    fea::{
        Error, Mesh, Projection, RigidMesh, RigidPairContact, RigidTriangleHistory, StackContacts,
        SurfaceCompliance, SurfaceMaterial, SurfaceResistance,
    },
    math::{Quat, Vec3},
};

const DT: f64 = 1. / 128.;
const G: f64 = 8.;
const R: f64 = 1. / 16.;
const V: f64 = 0.25;
const SLIDING: SurfaceMaterial = SurfaceMaterial {
    friction: 0.5,
    restitution: 0.,
};
const COMPLIANCE: SurfaceCompliance = SurfaceCompliance {
    normal: 1. / 32768.,
    tangent: 1. / 65536.,
    damping: 1. / 64.,
};

#[derive(Clone)]
struct Scene {
    mesh: Mesh,
    bodies: [RigidMesh; 2],
    history: RigidTriangleHistory,
}

impl Scene {
    fn new() -> Self {
        let mut mesh = Mesh::new(-G * Vec3::Z);
        mesh.use_lumped_gravity(); // The closed form gives weight to the bar mass too; ChMesh gives it none.
        for offset in [Vec3::ZERO, Vec3::X * 0.25, Vec3::Y * 0.25] {
            mesh.add_node(offset + Vec3::Z * (2. * R), false).unwrap();
        }
        for i in 0..3 {
            let p = mesh.node(i).unwrap().position;
            let anchor = mesh.add_node(p + Vec3::Z, true).unwrap();
            mesh.add_bar(i, anchor, 0.25, 16., 400., 0.).unwrap();
        }
        Self::with_mesh(mesh)
    }

    fn with_mesh(mesh: Mesh) -> Self {
        let floor = RigidMesh {
            vertices: vec![
                Vec3::new(-1., -1., 0.),
                Vec3::new(2., -1., 0.),
                Vec3::new(-1., 2., 0.),
            ],
            faces: vec![[0, 1, 2]],
            mass: 8.,
            inertia: Vec3::new(2., 3., 4.),
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            velocity: Vec3::Z * V,
            angular_velocity: Vec3::ZERO,
        };
        let tip = RigidMesh {
            vertices: vec![Vec3::ZERO, Vec3::X + Vec3::Z, Vec3::Y + Vec3::Z],
            position: Vec3::Z * (2. * R),
            velocity: Vec3::ZERO,
            ..floor.clone()
        };
        Self {
            mesh,
            bodies: [floor, tip],
            history: RigidTriangleHistory::default(),
        }
    }

    fn twist(spin: f64, floor: usize, penetration: f64) -> Self {
        // Chrono approximates imposed motion with 1e24 mass and inertia.
        // The prescribed Rust body keeps its ordinary mass and inertia.
        let mut scene = Self::with_mesh(Mesh::new(Vec3::ZERO));
        scene.bodies[0].velocity += Vec3::X;
        scene.bodies[0].angular_velocity = Vec3::Y * spin;
        scene.bodies[1].position.z -= penetration;
        scene.bodies.swap(0, floor);
        scene
    }

    fn twist_step(
        &mut self,
        floor: usize,
        law: SurfaceMaterial,
        compliance: Option<SurfaceCompliance>,
    ) -> RigidPairContact {
        let settings = projection();
        let prescribed = [floor == 0, floor == 1];
        let result = if let Some(value) = compliance {
            self.mesh.step_rigid_stack_compliant(
                DT,
                &mut self.bodies,
                &[],
                &[[R, R / 8.]; 2],
                &[law; 2],
                &[value; 2],
                &[(0, 0x7fff); 2],
                &prescribed,
                0.,
                settings,
                &mut self.history,
            )
        } else {
            self.mesh.step_rigid_stack_kinematic(
                DT,
                &mut self.bodies,
                &[],
                &[[R, R / 8.]; 2],
                &[law; 2],
                &[(0, 0x7fff); 2],
                &prescribed,
                0.,
                settings,
                &mut self.history,
            )
        }
        .unwrap();
        assert_eq!(result.pairs.len(), 1);
        let hit = result.pairs[0];
        assert_eq!(hit.bodies, [0, 1]);
        assert_eq!(hit.faces, [0, 0]);
        hit
    }

    fn step(
        &mut self,
        prescribed: [bool; 2],
        skin: bool,
        restitution: f64,
    ) -> Result<StackContacts, Error> {
        let law = SurfaceMaterial {
            friction: 0.,
            restitution,
        };
        let n = 2 + usize::from(skin);
        self.mesh.step_rigid_stack_kinematic(
            DT,
            &mut self.bodies,
            if skin { &[[0, 1, 2]] } else { &[] },
            &[[R, R / 8.]; 3][..n],
            &[law; 3][..n],
            &[(0, 0x7fff); 3][..n],
            &prescribed,
            0.,
            Projection::default(),
            &mut self.history,
        )
    }
}

fn projection() -> Projection {
    Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: chrono_rs::solver::ChronoPsor {
            max_iterations: 4,
            ..Default::default()
        },
    }
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-12,
        "{actual:?} versus {expected:?}"
    );
}

#[test]
fn restitution_uses_relative_velocity_in_either_registration_order() {
    for floor in 0..2 {
        let mut scene = Scene::new();
        scene.bodies.swap(0, floor);
        let result = scene.step([floor == 0, floor == 1], false, 0.5).unwrap();
        let support = &scene.bodies[floor];
        let tip = &scene.bodies[1 - floor];
        // The sole normal impulse acts on the tip's center line.
        let incoming = -G * DT;
        let outgoing = V + 0.5 * (V - incoming);
        near(tip.velocity, Vec3::Z * outgoing);
        near(tip.angular_velocity, Vec3::ZERO);
        near(tip.position, Vec3::Z * (2. * R + DT * outgoing));
        near(support.velocity, Vec3::Z * V);
        near(support.position, Vec3::Z * (V * DT));
        assert_eq!(result.pairs.len(), 1);
        let pair = result.pairs[0];
        assert_eq!(pair.bodies, [0, 1]);
        let normal = if floor == 0 { Vec3::Z } else { -Vec3::Z };
        near(pair.normal, normal);
        near(pair.force, normal * (tip.mass * (outgoing - incoming) / DT));
    }
}

#[test]
fn translating_and_tilting_plate_drives_each_skin_corner_at_its_witness() {
    let mut scene = Scene::new();
    scene.bodies[0].angular_velocity = Vec3::X;
    scene.bodies[1].position = 8. * Vec3::X;
    let result = scene.step([true, true], true, 0.).unwrap();
    assert_eq!(result.surface.rigid.len(), 3);
    for (id, hit) in result.surface.rigid {
        assert_eq!(id, 0);
        let speed = V + hit.point_a.y;
        near(hit.force, Vec3::Z * (2. * (speed / DT + G)));
    }
    for i in 0..3 {
        let node = scene.mesh.node(i).unwrap();
        let velocity = Vec3::Z * (V + node.reference.y);
        near(node.velocity, velocity);
        near(node.position, node.reference + velocity * DT);
    }
    near(scene.bodies[0].velocity, V * Vec3::Z);
    near(scene.bodies[0].angular_velocity, Vec3::X);
}

#[test]
fn prescribed_spin_is_body_local_and_ignores_gravity_and_gyroscopic_torque() {
    let mut scene = Scene::new();
    let body = &mut scene.bodies[1];
    body.position = 8. * Vec3::X;
    body.rotation = Quat::from_axis_angle(Vec3::Z, 0.7);
    body.angular_velocity = Vec3::new(1., -2., 0.5);
    body.velocity = Vec3::new(-0.25, 0.5, 1.);
    let start = body.clone();
    let omega = start.angular_velocity;
    for step in 1..=8 {
        scene.step([true, true], false, 0.).unwrap();
        let t = f64::from(step) * DT;
        let actual = &scene.bodies[1];
        let rotation = start.rotation * Quat::from_axis_angle(omega, omega.norm() * t);
        for axis in [Vec3::X, Vec3::Y] {
            near(actual.rotation.rotate(axis), rotation.rotate(axis));
        }
        near(actual.position, start.position + start.velocity * t);
        assert_eq!(actual.velocity, start.velocity);
        assert_eq!(actual.angular_velocity, omega);
    }
}

#[test]
fn overflow_on_second_prescribed_body_rolls_back_first_body_skin_and_history() {
    let mut scene = Scene::new();
    scene.bodies[1].position = 8. * Vec3::X;
    scene.step([true, true], true, 0.).unwrap();
    let mut reference = scene.clone();
    scene.bodies[1].angular_velocity = Vec3::X * f64::MAX;
    let incoming = scene.bodies.clone();
    assert!(scene.step([true, true], true, 0.).is_err());
    assert_eq!(scene.bodies, incoming);
    assert_eq!(scene.mesh.time(), reference.mesh.time());
    for i in 0..6 {
        let a = scene.mesh.node(i).unwrap();
        let b = reference.mesh.node(i).unwrap();
        assert_eq!((a.position, a.velocity), (b.position, b.velocity));
    }
    scene.bodies[1].angular_velocity = Vec3::ZERO;
    let expected = reference.step([true, true], true, 0.).unwrap();
    assert_eq!(scene.step([true, true], true, 0.).unwrap(), expected);
    assert_eq!(scene.bodies, reference.bodies);
}

#[test]
fn spinning_floor_transfers_signed_friction_and_torque_in_either_registration_order() {
    let law = SurfaceMaterial {
        friction: 0.5,
        restitution: 0.,
    };
    for floor in 0..2 {
        for spin in [-0.25, 0.25] {
            let mut scene = Scene::new();
            let x = 0.25;
            scene.bodies[0].angular_velocity = spin * Vec3::Z;
            scene.bodies[1].position.x = x;
            scene.bodies.swap(0, floor);
            let result = scene
                .mesh
                .step_rigid_stack_kinematic(
                    DT,
                    &mut scene.bodies,
                    &[],
                    &[[R, R / 8.]; 2],
                    &[law; 2],
                    &[(0, 0x7fff); 2],
                    &[floor == 0, floor == 1],
                    0.,
                    Projection::default(),
                    &mut scene.history,
                )
                .unwrap();
            assert_eq!(result.pairs.len(), 1);
            let pair = result.pairs[0];
            let sign = if floor == 0 { 1. } else { -1. };
            let force = sign * pair.force;
            let tip = &scene.bodies[1 - floor];
            // At x > 0 the plate moves along signed Y. The tip witness
            // is R below its center, so sticking also induces X spin.
            let impulse_y = spin * x / (tip.mass.recip() + R * R / tip.inertia.x);
            let impulse_z = tip.mass * (V + G * DT);
            assert!(impulse_y.abs() < law.friction * impulse_z);
            near(force * DT, Vec3::new(0., impulse_y, impulse_z));
            near(tip.velocity, Vec3::new(0., impulse_y / tip.mass, V));
            near(
                tip.angular_velocity,
                Vec3::X * (R * impulse_y / tip.inertia.x),
            );
            near(scene.bodies[floor].angular_velocity, spin * Vec3::Z);
            // The reaction torque on the driven shaft opposes its spin.
            let point = if floor == 0 {
                pair.point_a
            } else {
                pair.point_b
            };
            near(point, Vec3::new(x, 0., R));
            assert!(point.cross(-force).z * spin < 0.);
        }
    }
}

#[test]
fn rotating_translation_uses_predicted_center_only_for_rebound() {
    for spin in [-1., 1.] {
        let mut scene = Scene::new();
        scene.bodies[0].velocity += Vec3::X;
        scene.bodies[0].angular_velocity = Vec3::Y * spin;
        let result = scene.step([true, false], false, 0.5).unwrap();
        assert_eq!(result.pairs.len(), 1);
        // The incoming contact is on the center line. At the predicted
        // center its x arm is -DT, adding spin * DT to normal speed.
        let outgoing = V + 0.5 * (V + spin * DT + G * DT);
        near(scene.bodies[1].velocity, Vec3::Z * outgoing);
    }
}

#[test]
fn translating_and_rotating_support_matches_chrono_in_both_orders() {
    replay_support(
        include_str!("fea-bullet-twist.csv"),
        0.,
        SurfaceMaterial {
            friction: 0.,
            restitution: 0.5,
        },
        None,
    );
}

#[test]
fn compliant_sliding_support_matches_chrono_in_both_orders() {
    replay_support(
        include_str!("fea-bullet-compliant.csv"),
        1. / 1024.,
        SLIDING,
        Some(COMPLIANCE),
    );
}

#[test]
fn cohesive_tension_and_bond_failure_match_chrono_in_both_orders() {
    let mut rows = include_str!("fea-bullet-cohesive.csv").lines();
    let cohesion = 0.25;
    for tolerance in [0., 1e-12] {
        let mut settings = projection();
        settings.solver.tolerance = tolerance;
        for speed in [1. / 64., 1. / 16.] {
            for floor in 0..2 {
                let row = support_row::<54>(rows.next().unwrap(), speed, floor);
                let incoming = Vec3::Z * speed;
                let mut scene = Scene::with_mesh(Mesh::new(Vec3::ZERO));
                scene.bodies[0].velocity = Vec3::ZERO;
                scene.bodies[1].position.z += 1. / 1024.;
                scene.bodies[1].velocity = incoming;
                scene.bodies.swap(0, floor);
                let result = scene
                    .mesh
                    .step_rigid_stack_cohesive(
                        DT,
                        &mut scene.bodies,
                        &[],
                        &[[R, R / 8.]; 2],
                        &[SLIDING; 2],
                        &[SurfaceCompliance::default(); 2],
                        &[cohesion; 2],
                        &[(0, 0x7fff); 2],
                        &[floor == 0, floor == 1],
                        0.,
                        settings,
                        &mut scene.history,
                    )
                    .unwrap();
                assert_eq!(result.pairs.len(), 1);
                let hit = result.pairs[0];
                assert_eq!(hit.bodies, [0, 1]);
                assert_eq!(hit.faces, [0, 0]);
                assert_eq!(hit.distance, 1. / 1024.);
                let impulse = check_support(&row, floor, &scene.bodies, hit, incoming, Vec3::ZERO);
                let tip = &scene.bodies[1 - floor];
                // Cohesion is a raw impulse. Once separation requires more
                // tension than the bond supports, Chrono releases it entirely.
                if speed * tip.mass < cohesion {
                    assert!(impulse.z < 0. && impulse.z > -cohesion);
                    if tolerance > 0. {
                        // The initial separating residual passes the convergence
                        // test after one sweep, leaving a small outward speed.
                        assert!(tip.velocity.z > 1e-4 && tip.velocity.z < speed);
                    } else {
                        assert!(tip.velocity.z.abs() < 1e-9);
                    }
                } else {
                    assert_eq!(impulse, Vec3::ZERO);
                    assert_eq!(tip.velocity, incoming);
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn rolling_and_spinning_resistance_match_chrono_in_both_orders() {
    let mut rows = include_str!("fea-bullet-resistance.csv").lines();
    for case in 0..5 {
        let compliance = if case == 1 {
            COMPLIANCE
        } else {
            SurfaceCompliance::default()
        };
        let resistance = SurfaceResistance {
            rolling: if case == 4 { 0. } else { 1. / 32. },
            spinning: if case == 3 { 0. } else { 1. / 64. },
            rolling_compliance: if case == 1 { 1. / 131072. } else { 0. },
            spinning_compliance: if case == 1 { 1. / 262144. } else { 0. },
        };
        let incoming = Vec3::new(0.125, 0., -0.25);
        let spin = Vec3::new(1., -2., 3.) * if case == 2 { 0.001 } else { 1. };
        for floor in 0..2 {
            let row = support_row::<57>(rows.next().unwrap(), case as f64, floor);
            let mut scene = Scene::with_mesh(Mesh::new(Vec3::ZERO));
            scene.bodies[0].velocity = Vec3::ZERO;
            scene.bodies[1].position.z -= 1. / 1024.;
            scene.bodies[1].velocity = incoming;
            scene.bodies[1].angular_velocity = spin;
            scene.bodies.swap(0, floor);
            let result = scene
                .mesh
                .step_rigid_stack_resistance(
                    DT,
                    &mut scene.bodies,
                    &[],
                    &[[R, R / 8.]; 2],
                    &[SLIDING; 2],
                    &[compliance; 2],
                    &[0.; 2],
                    &[resistance; 2],
                    &[(0, 0x7fff); 2],
                    &[floor == 0, floor == 1],
                    0.,
                    projection(),
                    &mut scene.history,
                )
                .unwrap();
            assert_eq!(result.pairs.len(), 1);
            let hit = result.pairs[0];
            assert_eq!(hit.bodies, [0, 1]);
            assert_eq!(hit.faces, [0, 0]);
            let impulse = check_support(&row, floor, &scene.bodies, hit, incoming, spin);
            let tip = &scene.bodies[1 - floor];
            let applied = (tip.velocity - incoming) * tip.mass;
            let normal = impulse.z / DT;
            let roll = hit.torque.x.hypot(hit.torque.y);
            if case == 3 {
                // Zero spin length skips limiting the solved spin row.
                assert!(hit.torque.z.abs() > normal / 64.);
            } else {
                assert!(hit.torque.z.abs() <= resistance.spinning * normal + 1e-12);
            }
            if case == 2 {
                assert!(roll < resistance.rolling * normal);
                near(impulse, applied);
            } else if case == 4 {
                assert_eq!(roll, 0.);
                assert!(impulse.z > applied.z);
            } else {
                assert!((roll - resistance.rolling * normal).abs() < 1e-12);
                assert!(impulse.z - applied.z > 0.6);
            }
        }
    }
    assert!(rows.next().is_none());
}

fn replay_support(
    csv: &str,
    penetration: f64,
    law: SurfaceMaterial,
    compliance: Option<SurfaceCompliance>,
) {
    let mut rows = csv.lines();
    for spin in [-1., 1.] {
        for floor in 0..2 {
            let row = support_row::<54>(rows.next().unwrap(), spin, floor);
            let mut scene = Scene::twist(spin, floor, penetration);
            let hit = scene.twist_step(floor, law, compliance);
            let impulse = check_support(&row, floor, &scene.bodies, hit, Vec3::ZERO, Vec3::ZERO);
            assert!((impulse.x - law.friction * impulse.z).abs() < 1e-13);
        }
    }
    assert!(rows.next().is_none());
}

fn support_row<const N: usize>(line: &str, case: f64, floor: usize) -> [f64; N] {
    let mut fields = line.split(',');
    let row = std::array::from_fn(|_| fields.next().unwrap().parse().unwrap());
    assert!(fields.next().is_none());
    assert_eq!(row[..3], [case, floor as f64, 1.]);
    row
}

fn check_support(
    row: &[f64],
    floor: usize,
    bodies: &[RigidMesh; 2],
    hit: RigidPairContact,
    incoming: Vec3,
    initial_spin: Vec3,
) -> Vec3 {
    let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);

    // CSV reports floor to tip even when the tip was inserted first.
    let points = [hit.point_a, hit.point_b];
    let sign = if floor == 0 { 1. } else { -1. };
    near(hit.force * sign, xyz(3));
    assert!((hit.distance - row[6]).abs() < 1e-13);
    near(hit.normal * sign, xyz(7));
    near(points[floor], xyz(10));
    near(points[1 - floor], xyz(13));
    let tip = &bodies[1 - floor];
    let impulse = hit.force * (sign * DT);
    let applied = (tip.velocity - incoming) * tip.mass;
    let couple = hit.torque * sign;
    if row.len() == 57 {
        near(couple, xyz(54));
        // Chrono's angular projection can revise the reported normal
        // multiplier after the velocity increment has been applied.
        near(impulse - applied, Vec3::Z * (impulse.z - applied.z));
    } else {
        assert_eq!(couple, Vec3::ZERO);
        near(applied, impulse);
    }
    // The tip starts at identity with its witness R below the center.
    // The unconstrained predictor also applies the gyroscopic torque.
    let inertia = tip.inertia;
    let momentum = |omega: Vec3| {
        Vec3::new(
            inertia.x * omega.x,
            inertia.y * omega.y,
            inertia.z * omega.z,
        )
    };
    let initial = momentum(initial_spin);
    near(
        momentum(tip.angular_velocity) - initial,
        (-R * Vec3::Z).cross(applied) + (couple - initial_spin.cross(initial)) * DT,
    );

    for (slot, id) in [floor, 1 - floor].into_iter().enumerate() {
        let base = 16 + 19 * slot;
        let body = &bodies[id];
        let force = if id == 0 { -hit.force } else { hit.force };
        // GetContactTorque reports only the moment of the contact force
        // about the updated center. The direct couple is checked above.
        let torque = (points[id] - body.position).cross(force);
        near(force, xyz(base));
        near(torque, xyz(base + 3));
        near(body.position, xyz(base + 6));
        assert!((body.rotation.w - row[base + 9]).abs() < 1e-13);
        near(body.rotation.vector(), xyz(base + 10));
        near(body.velocity, xyz(base + 13));
        near(body.angular_velocity, xyz(base + 16));
    }
    impulse
}

#[test]
fn cached_compliance_matches_chrono_after_material_change_or_rebound() {
    let mut rows = include_str!("fea-bullet-reuse.csv").lines();
    for spin in [-1., 1.] {
        for floor in 0..2 {
            let sign = if floor == 0 { 1. } else { -1. };
            let mut start = Scene::twist(spin, floor, 1. / 1024.);
            let first = start.twist_step(floor, SLIDING, Some(COMPLIANCE));
            for (bounce, clear) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|field| field.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 17);
                assert_eq!(row[..4], [spin, floor as f64, clear as f64, bounce as f64]);
                let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
                // Chrono retains the previous normal and tangent compliance
                // terms when neither branch rewrites them on the next step.
                let mut scene = start.clone();
                near(xyz(4), Vec3::new(0.225, 0.1125, 0.1125));
                if clear == 1 {
                    scene.history.clear();
                    near(xyz(7), Vec3::ZERO);
                } else {
                    near(xyz(7), xyz(4));
                }
                let mut law = SLIDING;
                let mut compliance = COMPLIANCE;
                if bounce == 1 {
                    law.restitution = 0.5;
                    scene.bodies[1 - floor].velocity = -Vec3::Z;
                } else {
                    compliance.normal = 0.;
                    compliance.tangent = 0.;
                }
                let second = scene.twist_step(floor, law, Some(compliance));
                assert!((second.distance - row[10]).abs() < 1e-13);
                near(first.force * sign, xyz(11));
                near(second.force * sign, xyz(14));
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn combined_motion_requires_rebound_strictly_above_threshold() {
    for spin in [-1., 1.] {
        let rebound = 0.5 * (V + (G + spin) * DT);
        for (threshold, speed) in [(rebound, V), (rebound - 1e-10, V + rebound)] {
            let mut scene = Scene::new();
            scene.bodies[0].velocity += Vec3::X;
            scene.bodies[0].angular_velocity = Vec3::Y * spin;
            let law = SurfaceMaterial {
                friction: 0.,
                restitution: 0.5,
            };
            scene
                .mesh
                .step_rigid_stack_kinematic(
                    DT,
                    &mut scene.bodies,
                    &[],
                    &[[R, R / 8.]; 2],
                    &[law; 2],
                    &[(0, 0x7fff); 2],
                    &[true, false],
                    threshold,
                    Projection::default(),
                    &mut scene.history,
                )
                .unwrap();
            near(scene.bodies[1].velocity, Vec3::Z * speed);
        }
    }
}

#[test]
fn skin_compliance_uses_face_properties_and_skips_rebound() {
    // With DT/8 overlap, half stabilization gives h = 2 DT. The smaller
    // damping time is DT, so recovery is 1/24 m/s before clamping and
    // the face adds DT² / (2 DT * 3 DT) to each node's inverse mass.
    for (restitution, overlap, stabilization, limit, recovery, cfm) in [
        (0., 0., 1., 0., 0., 0.5),
        (0., DT / 8., 0.5, 1., 1. / 24., 1. / 6.),
        (0., DT / 8., 0.5, 1. / 64., 1. / 64., 1. / 6.),
        (0., DT / 8., 0., 1., 0., 0.),
        (0.5, DT / 8., 0.5, 1., 0., 0.),
    ] {
        let mut scene = Scene::new();
        scene.bodies[0].position.z = overlap;
        scene.bodies[1].position = 8. * Vec3::X;
        let law = SurfaceMaterial {
            friction: 0.,
            restitution,
        };
        let floor = SurfaceCompliance {
            damping: DT,
            ..Default::default()
        };
        let face = SurfaceCompliance {
            normal: DT * DT,
            tangent: DT * DT,
            damping: 2. * DT,
        };
        let result = scene
            .mesh
            .step_rigid_stack_compliant(
                DT,
                &mut scene.bodies,
                &[[0, 1, 2]],
                &[[R, R / 8.]; 3],
                &[law; 3],
                &[floor, SurfaceCompliance::default(), face],
                &[(0, 0x7fff); 3],
                &[true, true],
                0.,
                Projection {
                    stabilization,
                    max_recovery_speed: limit,
                    ..Default::default()
                },
                &mut scene.history,
            )
            .unwrap();
        let impulse = ((1. + restitution) * (V + G * DT) + recovery) / (0.5 + cfm);
        assert_eq!(result.surface.rigid.len(), 3);
        for (id, hit) in result.surface.rigid {
            assert_eq!(id, 0);
            near(hit.force, Vec3::Z * (impulse / DT));
        }
        for i in 0..3 {
            near(
                scene.mesh.node(i).unwrap().velocity,
                Vec3::Z * (impulse / 2. - G * DT),
            );
        }
    }
}

#[test]
fn rolling_and_sliding_pairs_have_separate_compliance_slots() {
    let [floor, tip] = Scene::new().bodies;
    let mut history = RigidTriangleHistory::default();
    let rolling = SurfaceResistance {
        rolling: 0.1,
        ..Default::default()
    };
    let plain = SurfaceResistance::default();
    let soft = SurfaceCompliance {
        normal: DT * DT / 8.,
        tangent: DT * DT / 8.,
        damping: 0.,
    };
    let hard = SurfaceCompliance::default();
    let mut trial = |resistance, compliance| {
        // Both tips touch the same prescribed floor. The masks exclude
        // tip-to-tip contacts. Repeat the pose to isolate the slot state.
        let mut bodies = [floor.clone(), tip.clone(), tip.clone()];
        Mesh::new(Vec3::ZERO)
            .step_rigid_stack_resistance(
                DT,
                &mut bodies,
                &[],
                &[[R, R / 8.]; 3],
                &[SLIDING; 3],
                &[hard, compliance, hard],
                &[0.; 3],
                &[rolling, resistance, plain],
                &[(0, 2), (1, 1), (1, 1)],
                &[true, false, false],
                0.,
                Projection {
                    stabilization: 1.,
                    ..Default::default()
                },
                &mut history,
            )
            .unwrap()
            .pairs
    };
    let full = tip.mass * V / DT;
    for law in [soft, hard] {
        let pairs = trial(rolling, law);
        assert_eq!(pairs.len(), 2);
        assert_eq!(pairs[0].bodies, [0, 2]);
        assert_eq!(pairs[1].bodies, [0, 1]);
        assert!((pairs[0].force.z - full).abs() < 1e-9);
        assert!((pairs[1].force.z - full / 2.).abs() < 1e-9);
    }
    // A step with no rolling contacts discards the rolling slot.
    for law in [plain, rolling] {
        let pairs = trial(law, hard);
        assert_eq!(pairs.len(), 2);
        assert!(pairs.iter().all(|p| (p.force.z - full).abs() < 1e-9));
    }
}
