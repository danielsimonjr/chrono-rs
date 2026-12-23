//! NSC collision envelopes change detection distance, not physical witnesses.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    surface::TriangleMesh,
};
use std::f64::consts::FRAC_PI_2;

const E: f64 = 1. / 128.;
const DT: f64 = 1. / 32.;

fn sphere(z: f64) -> Body {
    let mut b = Body::new(2., z * Vec3::Z).unwrap();
    b.radius = 0.5;
    b
}

fn triangle(z: f64, fixed: bool, radius: f64) -> Body {
    let obj = if fixed {
        "v -2 -2 0\nv 2 -2 0\nv 0 2 0\nf 1 2 3"
    } else {
        "v -0.125 -0.125 0\nv 0 0.25 0\nv 0.125 -0.125 0\nf 1 2 3"
    };
    let mut b = Body::new(2., z * Vec3::Z).unwrap();
    b.mesh = Some(CollisionMesh::new(TriangleMesh::from_obj(obj).unwrap()).unwrap());
    b.mesh_sweep_radius = radius;
    b.fixed = fixed;
    b
}

fn scene(mut support: Body, mut probe: Body, reverse: bool) -> System {
    let mut system = System::new(Vec3::ZERO);
    system.set_spring_damper();
    system.joint_solver = chrono_rs::joints::Solver::Psor;
    // This test checks the analytic contact path, not the Bullet default.
    system.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    system.set_nsc(Some(Nsc {
        friction: 0.,
        recovery: 1.,
        restitution: 0.,
        ..Default::default()
    }));
    support.fixed = true;
    support.collision_envelope = E / 2.;
    probe.collision_envelope = 1.5 * E;
    if reverse {
        std::mem::swap(&mut support, &mut probe);
    }
    system.add_body(support);
    system.add_body(probe);
    system
}

#[test]
fn bodies_start_with_the_suggested_envelope_and_clamped_margin_of_chsystemnsc() {
    // ChSystemNSC.cpp:41-42 suggest an envelope of 0.03 m and a safe margin of 0.01 m.
    // Bullet rounds boxes and cylinders by the unclamped margin; a shape whose
    // shortest half-extent does not exceed it keeps the clamps of
    // ChCollisionModelBullet.cpp:137 (a tenth of the shortest box side) and :147
    // (a fifth of the smaller of radius and half-height).
    assert_eq!(Body::NSC_ENVELOPE, 0.03);
    assert_eq!(Body::SAFE_MARGIN, 0.01);
    let plain = Body::new(1., Vec3::ZERO).unwrap();
    assert_eq!(plain.collision_envelope, 0.03);
    assert_eq!(
        (plain.mesh_box_margin, plain.mesh_cylinder_margin),
        (0., 0.)
    );
    let wide = Body::cuboid(1., Vec3::ZERO, Vec3::new(1., 2., 0.5)).unwrap();
    assert_eq!(wide.mesh_box_margin, 0.01);
    let thin = Body::cuboid(1., Vec3::ZERO, Vec3::new(1., 0.04, 0.5)).unwrap();
    assert_eq!(thin.mesh_box_margin, 0.01);
    let plate = Body::cuboid(1., Vec3::ZERO, Vec3::new(1., 0.02, 0.5)).unwrap();
    assert_eq!(plate.mesh_box_margin, 0.1 * 0.02);
    let wheel = Body::cylinder(1., Vec3::ZERO, 0.5, 0.25).unwrap();
    assert_eq!(wheel.mesh_cylinder_margin, 0.01);
    let disk = Body::cylinder(1., Vec3::ZERO, 0.5, 0.02).unwrap();
    assert_eq!(disk.mesh_cylinder_margin, 0.2 * 0.01);
    let rod = Body::cylinder(1., Vec3::ZERO, 0.008, 1.).unwrap();
    assert_eq!(rod.mesh_cylinder_margin, 0.2 * 0.008);
    for body in [&wide, &thin, &plate, &wheel, &disk, &rod] {
        assert_eq!(body.collision_envelope, 0.03);
    }
    // Spheres and capsules keep their radius as the Bullet margin.
    let capsule = Body::capsule(1., Vec3::ZERO, 0.25, 0.5).unwrap();
    assert_eq!(
        (capsule.mesh_box_margin, capsule.mesh_cylinder_margin),
        (0., 0.)
    );
    // The SMC envelope of ChSystemSMC.cpp:50 is zero: the envelope acts in NSC only.
    let mut world = System::new(-9.81 * Vec3::Z);
    world.set_spring_damper();
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    let mut floor = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(4., 4., 1.)).unwrap();
    floor.fixed = true;
    world.add_body(floor);
    world.add_body(sphere(0.5 + 0.02));
    world.step(1e-3).unwrap();
    assert!(world.contact_reports().is_empty());
    assert!(world.set_nsc(Some(Nsc::default())));
    world.step(1e-3).unwrap();
    assert_eq!(world.contact_reports().len(), 1);
}

#[test]
fn mesh_witnesses_include_sweeps_and_exclude_envelopes() {
    for (a, b) in [(0., 0.), (E, 0.), (0., E), (E, 2. * E)] {
        for reverse in [false, true] {
            let mut world = scene(
                triangle(0., true, a),
                triangle(a + b + E, false, b),
                reverse,
            );
            let id = usize::from(!reverse);
            let hits = world.contacts().unwrap();
            assert_eq!(hits.len(), 3);
            for hit in hits {
                let c = hit.contact;
                let (lower, upper) = if hit.a == id {
                    (c.point_b, c.point_a)
                } else {
                    (c.point_a, c.point_b)
                };
                assert_eq!(lower.z, a);
                assert_eq!(upper.z, a + E);
                assert_eq!(c.depth, E);
            }
            world.body_mut(id).unwrap().position.z += E;
            assert!(world.contacts().unwrap().is_empty());
            world.body_mut(id).unwrap().position.z -= E;
            world.body_mut(id).unwrap().velocity = -Vec3::Z;
            world.step(DT).unwrap();
            assert!((world.body(id).unwrap().velocity.z + E / DT).abs() < 1e-7);
        }
    }
}

#[test]
fn predictive_gap_limits_closure_without_repelling_stationary_bodies() {
    for solver in [Solver::Psor, Solver::BarzilaiBorweinContact] {
        for reverse in [false, true] {
            for speed in [0., -0.25, -1.] {
                let mut world = scene(sphere(-0.5), sphere(0.5 + 2. * E), reverse);
                world.joint_solver = solver;
                let id = usize::from(!reverse);
                assert_eq!(world.contacts().unwrap()[0].contact.depth, 2. * E);
                world.body_mut(id).unwrap().velocity = speed * Vec3::Z;
                world.step(DT).unwrap();
                let target = speed.max(-2. * E / DT);
                assert!((world.body(id).unwrap().velocity.z - target).abs() < 1e-9);
                assert!(
                    (world.contact_load(id).unwrap().force.z * DT - 2. * (target - speed)).abs()
                        < 1e-9
                );
            }
        }
    }
}

#[test]
fn zero_envelope_tangency_rebounds_only_in_coupled_nsc() {
    let coupled = Solver::BarzilaiBorweinContact;
    let nsc = Nsc {
        friction: 0.,
        recovery: 0.,
        restitution: 0.5,
        ..Default::default()
    };
    let floor = Body::cuboid(2., -0.5 * Vec3::Z, Vec3::new(8., 4., 1.)).unwrap();
    for mut support in [sphere(-0.5), floor] {
        support.fixed = true;
        support.collision_envelope = 0.;
        for reverse in [false, true] {
            for (solver, material, gap, rebound) in [
                (coupled, Some(nsc), 0., true),
                (coupled, Some(nsc), f64::EPSILON, false),
                (Solver::Psor, Some(nsc), 0., false),
                (coupled, None, 0., false),
                (Solver::Psor, None, 0., false),
            ] {
                let mut world = System::new(Vec3::ZERO);
                world.set_spring_damper();
                world.joint_solver = chrono_rs::joints::Solver::Psor;
                world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
                world.joint_solver = solver;
                assert!(world.set_nsc(material));
                let mut ball = sphere(0.5 + gap);
                ball.collision_envelope = 0.;
                ball.velocity = -Vec3::Z;
                let mut pair = [support.clone(), ball];
                if reverse {
                    pair.reverse();
                }
                for body in pair {
                    world.add_body(body);
                }
                let id = usize::from(!reverse);
                let hits = world.contacts().unwrap();
                assert_eq!(hits.len(), usize::from(rebound));
                if rebound {
                    assert_eq!(hits[0].contact.depth, 0.);
                    assert_eq!(hits[0].contact.point_a, Vec3::ZERO);
                    assert_eq!(hits[0].contact.point_b, Vec3::ZERO);
                }
                world.step(DT).unwrap();
                let impulse = if rebound { 3. } else { 0. };
                let load = world.contact_load(id).unwrap();
                assert!((load.force.z * DT - impulse).abs() < 1e-9);
                assert!((world.body(id).unwrap().velocity.z - (impulse / 2. - 1.)).abs() < 1e-9);
            }
        }
    }
}

#[test]
fn all_primitive_pairs_keep_the_physical_surface_gap() {
    let shapes = |z| {
        let p = z * Vec3::Z;
        [
            sphere(z),
            Body::cuboid(2., p, Vec3::new(1., 1., 1.)).unwrap(),
            Body::capsule(2., p, 0.25, 0.5).unwrap(),
            Body::cylinder(2., p, 0.5, 1.).unwrap(),
        ]
    };
    for a in shapes(-0.5) {
        for b in shapes(0.5 + E) {
            let mut world = scene(a.clone(), b, false);
            let hits = world.contacts().unwrap();
            assert!(!hits.is_empty());
            for h in hits {
                assert!((h.contact.depth - E).abs() < 1e-8, "{h:?}");
            }
            world.set_nsc(None);
            assert!(world.contacts().unwrap().is_empty());
        }
    }
}

#[test]
fn swept_mesh_sphere_physical_witnesses_on_both_sides() {
    for sign in [-1., 1.] {
        for reverse in [false, true] {
            let mut system = scene(
                triangle(0., true, 4. * E),
                sphere(sign * (0.5 + 5. * E)),
                reverse,
            );
            for (solver, radius) in [(Solver::Psor, 0.5), (Solver::BarzilaiBorweinContact, 0.1)] {
                system.joint_solver = solver;
                let hits = system.contacts().unwrap();
                assert_eq!(hits.len(), 1);
                let c = hits[0].contact;
                assert_eq!(c.point_a, sign * 4. * E * Vec3::Z);
                assert_eq!(c.point_b, sign * 5. * E * Vec3::Z);
                assert_eq!(c.normal, sign * Vec3::Z);
                assert_eq!(c.depth, E);
                assert_eq!(c.effective_radius, radius);
            }
            system.set_nsc(None);
            assert!(system.contacts().unwrap().is_empty());
            system.body_mut(usize::from(!reverse)).unwrap().position =
                sign * (0.5 + 3. * E) * Vec3::Z;
            assert_eq!(system.contacts().unwrap()[0].contact.depth, -E);
        }
    }
}

#[test]
fn swept_mesh_capsule_end_cap_on_a_shared_edge() {
    let obj = "v -1 -1 0\nv 1 -1 0\nv 1 1 0\nv -1 1 0\nf 1 2 3\nf 1 3 4";
    let mut sheet = Body::new(2., Vec3::ZERO).unwrap();
    sheet.mesh = Some(CollisionMesh::new(TriangleMesh::from_obj(obj).unwrap()).unwrap());
    let sweep = 4. * E;
    sheet.mesh_sweep_radius = sweep;
    for sign in [-1., 1.] {
        // The end cap has radius 1/4 and its center is 1/4 from the midpoint.
        for gap in [-E, 0., E, 2. * E] {
            let center = sign * (0.5 + sweep + gap) * Vec3::Z;
            let capsule = Body::capsule(2., center, 0.25, 0.5).unwrap();
            let mut world = scene(sheet.clone(), capsule, sign < 0.);
            let envelope = if gap > 0. {
                2. * E
            } else {
                world.body_mut(0).unwrap().collision_envelope = 0.;
                world.body_mut(1).unwrap().collision_envelope = 0.;
                0.
            };
            // Coupled NSC retains one witness per triangle, even at tangency.
            // The other paths merge the seam and require strict overlap.
            let coupled = Solver::BarzilaiBorweinContact;
            for (solver, nsc, count, radius) in [
                (coupled, true, 2, 0.1),
                (Solver::Psor, true, usize::from(gap < envelope), 0.25),
                (coupled, false, usize::from(gap < 0.), 0.25),
            ] {
                world.joint_solver = solver;
                assert!(world.set_nsc(nsc.then(Nsc::default)));
                let hits = world.contacts().unwrap();
                assert_eq!(hits.len(), count, "{solver:?}, nsc={nsc}, gap={gap}");
                for hit in hits {
                    let c = hit.contact;
                    assert!((c.point_a - sign * sweep * Vec3::Z).norm() < 1e-12);
                    assert!((c.point_b - sign * (sweep + gap) * Vec3::Z).norm() < 1e-12);
                    assert!((c.normal - sign * Vec3::Z).norm() < 1e-12);
                    assert!((c.depth - gap).abs() < 1e-12);
                    assert_eq!(c.effective_radius, radius);
                }
            }
        }
    }
}

#[test]
fn mesh_breaking_threshold_requires_overlapping_child_bounds() {
    let mut world = System::new(Vec3::ZERO);
    world.set_spring_damper();
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    world.set_nsc(Some(Nsc::default()));
    world.joint_solver = Solver::BarzilaiBorweinContact;
    // The breaking distance of a zero envelope: 0.3 times the sweep.
    let mut fixed = triangle(0., true, 4. * E);
    fixed.collision_envelope = 0.;
    world.add_body(fixed);
    let mut ball = sphere(0.5 + 5. * E);
    ball.collision_envelope = 0.;
    let id = world.add_body(ball);
    assert!(world.contacts().unwrap().is_empty());
    // Approach the lower edge obliquely. A gap of E is inside 0.3 * 4E.
    let edge = Vec3::new(0., -2., 0.);
    let n = Vec3::new(0., -0.6, 0.8);
    world.body_mut(id).unwrap().position = edge + (0.5 + 5. * E) * n;
    let hits = world.contacts().unwrap();
    assert_eq!(hits.len(), 1);
    assert!((hits[0].contact.depth - E).abs() < 1e-14);
    world.body_mut(id).unwrap().position = edge + (0.5 + 6. * E) * n;
    assert!(world.contacts().unwrap().is_empty());
}

#[test]
fn parallel_capsule_uses_bullet_support_order_for_the_moment_arm() {
    // Single-triangle fixtures from src/tests/rust/mesh-capsule.sh.
    let obj = "v 0 0 0\nv 2 0 0\nv 0 2 0\nf 1 2 3";
    let mut floor = Body::new(1., Vec3::ZERO).unwrap();
    floor.fixed = true;
    floor.mesh = Some(CollisionMesh::new(TriangleMesh::from_obj(obj).unwrap()).unwrap());
    let mut probe = Body::capsule(2., Vec3::new(0.5, 0.5, 0.25 - 5. * E), 0.25, 0.5).unwrap();
    probe.orientation = chrono_rs::math::Quat::new(0.5, 0.5, 0.5, 0.5);
    probe.inertia = Vec3::new(1., 1., 1.);
    probe.velocity = -2. * Vec3::Z;
    for (reverse, arm) in [(false, 0.25), (true, 0.1)] {
        let mut system = System::new(Vec3::ZERO);
        system.set_spring_damper();
        system.joint_solver = chrono_rs::joints::Solver::Psor;
        system.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
        system.set_nsc(Some(Nsc {
            friction: 0.,
            recovery: 1.,
            max_recovery_speed: 8.,
            restitution: 0.,
            ..Default::default()
        }));
        system.joint_solver = Solver::BarzilaiBorweinContact;
        let mut bodies = [floor.clone(), probe.clone()];
        if reverse {
            bodies.reverse();
        }
        for b in bodies {
            system.add_body(b);
        }
        let hits = system.contacts().unwrap();
        assert_eq!(hits.len(), 1);
        assert!((hits[0].contact.point_a.x - (0.5 + arm)).abs() < 1e-12);
        let dt = 1. / 64.;
        system.step(dt).unwrap();
        let id = usize::from(!reverse);
        let impulse = 4.5 / (0.5 + arm * arm);
        assert!((system.contact_load(id).unwrap().force.z * dt - impulse).abs() < 1e-9);
        assert!((system.body(id).unwrap().angular_velocity.y + arm * impulse).abs() < 1e-9);
    }
}

// Repeatable numbers in [0, 1).
struct Sampler(u64);

impl Sampler {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn direction(&mut self) -> Vec3 {
        let v = Vec3::new(self.unit(), self.unit(), self.unit()) * 2. - Vec3::new(1., 1., 1.);
        v.normalized()
    }
}

// Sphere, box, capsule or cylinder: radii or half extents, and half length.
#[derive(Clone, Copy, Debug)]
struct Solid {
    kind: usize,
    half: Vec3,
}

impl Solid {
    fn body(self, position: Vec3, rotation: Quat) -> Body {
        let Vec3 { x: r, z: h, .. } = self.half;
        let mut body = match self.kind {
            0 => Body::new(2., position).unwrap(),
            1 => Body::cuboid(2., position, 2. * self.half).unwrap(),
            2 => Body::capsule(2., position, r, 2. * h).unwrap(),
            _ => Body::cylinder(2., position, r, 2. * h).unwrap(),
        };
        if self.kind == 0 {
            body.radius = r;
        }
        body.orientation = rotation;
        body
    }

    // Outermost point along a direction, both in local axes.
    fn support(self, n: Vec3) -> Vec3 {
        let end = |x: f64, h: f64| if x.abs() < 1e-12 { 0. } else { h * x.signum() };
        let Vec3 { x: r, z: h, .. } = self.half;
        match self.kind {
            0 => r * n,
            1 => Vec3::new(end(n.x, r), end(n.y, self.half.y), end(n.z, h)),
            2 => r * n + end(n.z, h) * Vec3::Z,
            _ => {
                let d = n.x.hypot(n.y);
                let s = if d < 1e-12 { 0. } else { r / d };
                Vec3::new(s * n.x, s * n.y, end(n.z, h))
            }
        }
    }

    // Signed distance of a point to the surface, exact on the surface.
    fn outside(self, p: Vec3) -> f64 {
        let Vec3 { x: r, y, z: h } = self.half;
        match self.kind {
            0 => p.norm() - r,
            1 => (p.x.abs() - r).max(p.y.abs() - y).max(p.z.abs() - h),
            2 => p.x.hypot(p.y).hypot((p.z.abs() - h).max(0.)) - r,
            _ => (p.x.hypot(p.y) - r).max(p.z.abs() - h),
        }
    }
}

// Tolerances: 1e-9 on each gap and on the offset between the witnesses, 1e-8 on
// the distance of a witness to its surface and 1e-5 on the normal. The convex
// search stops at a depth error of 1e-12. A shift s of a tangent point on a curve
// of radius r changes the depth by s^2 / 2r, so the place of a touching contact
// is known to 1e-6 only, and its gap to 1e-8.
#[test]
fn witnesses_of_every_pair_lie_on_the_shapes_across_the_envelope() {
    let mut random = Sampler(0x9E37_79B9_7F4A_7C15);
    let total = 2. * E;
    for i in 0..4800 {
        let mut solid = |kind| Solid {
            kind,
            half: Vec3::new(
                0.2 + random.unit(),
                0.2 + random.unit(),
                0.2 + random.unit(),
            ),
        };
        let (a, b) = (solid(i % 4), solid(i / 4 % 4));
        // Random attitudes, and quarter turns that give flat faces.
        let mut turn = |axis: Vec3| {
            let quarter = Quat::from_axis_angle(axis, (3. * random.unit()).floor() * FRAC_PI_2);
            if i % 32 < 16 {
                quarter
            } else {
                Quat::from_axis_angle(random.direction(), 7. * random.unit()) * quarter
            }
        };
        let (qa, qb) = (turn(Vec3::X), turn(Vec3::Y));
        let n = match i % 5 {
            0 => qa.rotate(Vec3::X),
            1 => qa.rotate(-Vec3::Z),
            2 => qb.rotate(Vec3::Z),
            _ => random.direction(),
        };
        let pa = qa.rotate(a.support(qa.conjugate().rotate(n)));
        let pb = qb.rotate(b.support(qb.conjugate().rotate(-n)));
        for gap in [
            -1e-4,
            -1e-9,
            0.,
            1e-12,
            1e-9,
            1e-6,
            1e-3,
            0.9 * total,
            1.01 * total,
        ] {
            // The planes through both points are normal to n, so the gap is
            // the distance of the solids.
            let position = pa + gap * n - pb;
            let mut world = scene(a.body(Vec3::ZERO, qa), b.body(position, qb), false);
            let hits = world.contacts().unwrap();
            let name = format!("pair {i}, gap {gap}, {a:?} {qa:?}, {b:?} {qb:?}, n {n:?}");
            assert_eq!(hits.is_empty(), gap > total, "{name}");
            let mut nearest = f64::INFINITY;
            let touching = gap <= 1e-6;
            for hit in hits {
                let c = hit.contact;
                let (on_a, on_b, normal) = if hit.a == 0 {
                    (c.point_a, c.point_b, c.normal)
                } else {
                    (c.point_b, c.point_a, -c.normal)
                };
                assert!(c.depth < total, "{name}: {c:?}");
                assert!(
                    (on_b - on_a - c.depth * normal).norm() < 1e-9,
                    "{name}: {c:?}"
                );
                let off_a = a.outside(qa.conjugate().rotate(on_a));
                let off_b = b.outside(qb.conjugate().rotate(on_b - position));
                let limit = if touching { 1e-6 } else { 1e-8 };
                assert!(
                    off_a.abs().max(off_b.abs()) < limit,
                    "{name}: {off_a:e} {off_b:e} {c:?}"
                );
                nearest = nearest.min(c.depth);
                if gap >= 1e-3 && c.depth <= gap + 1e-9 {
                    assert!((normal - n).norm() < 1e-5, "{name}: {c:?}");
                }
            }
            if gap >= 0. && gap <= total {
                let limit = if touching { 1e-8 } else { 1e-9 };
                assert!((nearest - gap).abs() < limit, "{name}: nearest {nearest}");
            }
        }
    }
}
