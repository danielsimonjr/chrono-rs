//! NSC collision envelopes change detection distance, not physical witnesses.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, Nsc, System},
    surface::TriangleMesh,
};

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
    system.set_nsc(Some(Nsc {
        friction: 0.,
        recovery: 1.,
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
