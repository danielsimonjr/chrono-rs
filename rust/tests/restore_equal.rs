//! Restored rigid worlds step exactly as the live world after body edits.
//!
//! Each scene uses non-smooth contact, the scalar mesh dispatcher and one
//! of the coupled or sequential solvers, then edits bodies between steps.
//! A body replaced through `System::body_mut` leaves dispatcher slots and
//! child caches that the next step releases in Bullet order. The restored
//! world must keep them, so both worlds stay bitwise equal.
use chrono_rs::geometry::CollisionMesh;
use chrono_rs::joints::Solver;
use chrono_rs::math::Vec3;
use chrono_rs::physics::{Body, MeshContactMode, Nsc, System};
use chrono_rs::surface::TriangleMesh;

/// xorshift64 generator for reproducible scenes.
struct Rng(u64);
impl Rng {
    fn u(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn f(&mut self) -> f64 {
        (self.u() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn r(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.f()
    }
    fn i(&mut self, n: usize) -> usize {
        (self.u() % n as u64) as usize
    }
}
fn fan(count: usize, s: f64) -> CollisionMesh {
    let mut v = vec![s * Vec3::Y];
    v.extend((0..=count).map(|i| (i as f64 * s - s) * Vec3::X));
    let f = (1..=count).map(|i| [0, i, i + 1]).collect();
    CollisionMesh::new(TriangleMesh::new(v, f).unwrap()).unwrap()
}
fn random_body(g: &mut Rng) -> Body {
    let p = Vec3::new(g.r(-0.5, 0.5), g.r(-0.5, 0.5), g.r(-0.3, 0.6));
    let mut b = match g.i(5) {
        0 => {
            let mut b = Body::new(1., p).unwrap();
            // Spheres and meshes take no envelope; boxes, capsules and cylinders keep the
            // envelope and margin of their constructors.
            b.collision_envelope = 0.;
            b.radius = g.r(0.1, 0.4);
            b
        }
        1 => Body::cuboid(
            1.,
            p,
            Vec3::new(g.r(0.2, 0.6), g.r(0.2, 0.6), g.r(0.2, 0.6)),
        )
        .unwrap(),
        2 => Body::capsule(1., p, g.r(0.1, 0.3), g.r(0.1, 0.5)).unwrap(),
        3 => Body::cylinder(1., p, g.r(0.1, 0.3), g.r(0.1, 0.5)).unwrap(),
        _ => {
            let mut b = Body::new(1., p).unwrap();
            // Spheres and meshes take no envelope; boxes, capsules and cylinders keep the
            // envelope and margin of their constructors.
            b.collision_envelope = 0.;
            b.mesh = Some(fan(1 + g.i(3), g.r(0.5, 1.5)));
            b.mesh_sweep_radius = 0.02;
            b
        }
    };
    b.fixed = g.i(4) == 0;
    b.velocity = Vec3::new(g.r(-1., 1.), g.r(-1., 1.), g.r(-1., 1.));
    b.angular_velocity = Vec3::new(g.r(-1., 1.), g.r(-1., 1.), g.r(-1., 1.));
    b
}

#[derive(Clone, Copy)]
enum Last {
    Replace,
    Fixed,
    Filter,
    Mesh,
    Add,
}

fn scene(seed: u64, last: Last) -> System {
    let mut g = Rng(seed.wrapping_mul(0x9E3779B97F4A7C15) | 1);
    let solvers = [
        Solver::Psor,
        Solver::BarzilaiBorweinContact,
        Solver::PJacobi,
        Solver::ChronoPsor,
        Solver::Apgd,
    ];
    let mut w = System::new(Vec3::new(0., 0., -9.81));
    w.mesh_contact_mode = MeshContactMode::Scalar;
    w.joint_solver = solvers[g.i(5)];
    assert!(w.set_nsc(Some(Nsc::default())));
    for _ in 0..2 + g.i(4) {
        let b = random_body(&mut g);
        w.add_body(b);
    }
    let n = w.bodies().len();
    for _ in 0..1 + g.i(4) {
        for _ in 0..g.i(4) {
            if w.step(0.005).is_err() {
                break;
            }
        }
        match g.i(4) {
            0 => {
                let (id, family) = (g.i(n), g.i(4) as u8);
                let mask = [0xffff, 0xfffe, 0, 0x5555][g.i(4)];
                assert!(w.set_collision_filter(id, family, mask));
            }
            1 => {
                let (id, fixed) = (g.i(n), g.i(2) == 0);
                w.body_mut(id).unwrap().fixed = fixed;
            }
            2 => {
                let _ = g.i(n);
                let b = random_body(&mut g);
                w.add_body(b);
            }
            _ => {
                let id = g.i(n);
                let b = random_body(&mut g);
                *w.body_mut(id).unwrap() = b;
            }
        }
    }
    let id = g.i(w.bodies().len());
    let b = random_body(&mut g);
    match last {
        Last::Replace => *w.body_mut(id).unwrap() = b,
        Last::Fixed => {
            let body = w.body_mut(id).unwrap();
            body.fixed = !body.fixed;
        }
        Last::Filter => assert!(w.set_collision_filter(id, 1, 0xfffd)),
        Last::Mesh => {
            let body = w.body_mut(id).unwrap();
            if b.mesh.is_some() {
                body.radius = 0.;
                body.cuboid = None;
                body.capsule = None;
                body.cylinder = None;
                // Box and cylinder rounding is invalid on a mesh.
                (body.mesh_box_margin, body.mesh_cylinder_margin) = (0., 0.);
                body.mesh_sweep_radius = 0.02;
            } else {
                body.mesh_sweep_radius = 0.;
            }
            body.mesh = b.mesh;
        }
        Last::Add => {
            w.add_body(b);
        }
    }
    w
}

// Compare every body bit for bit for six steps after the restore, and the
// saved bytes after each step.
fn replay(seed: u64, last: Last) {
    let mut live = scene(seed, last);
    let bytes = live.checkpoint().unwrap();
    let mut restored = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(restored.checkpoint().unwrap(), bytes, "seed {seed}");
    for step in 0..6 {
        let (a, b) = (live.step(0.005), restored.step(0.005));
        assert_eq!(a.is_ok(), b.is_ok(), "seed {seed} step {step}");
        let saved = live.checkpoint();
        assert!(saved == restored.checkpoint(), "seed {seed} step {step}");
        if a.is_err() {
            return;
        }
        for (x, y) in live.bodies().iter().zip(restored.bodies()) {
            let same = x.position == y.position
                && x.velocity == y.velocity
                && x.orientation == y.orientation
                && x.angular_velocity == y.angular_velocity;
            assert!(same, "seed {seed} step {step}");
        }
    }
}

#[test]
fn replaced_bodies_keep_stale_dispatcher_slots_after_restore() {
    // Without the raw history record these restores diverge: 2405 through
    // the manifold order, 1917 through the dispatch and manifold orders and
    // 2430 through a stale child cache. 2423 needs the fixed slots as well.
    for seed in [2405, 1917, 2430, 2423] {
        replay(seed, Last::Replace);
    }
}

#[test]
fn stale_trees_keep_pending_filter_edits_after_restore() {
    // The last edit removes a collider, so the committed tree no longer
    // fits the bodies. The next step still reads its filter edits and
    // drops the manifolds of the rebound body: 786 and 3529 then save
    // different bytes, 6999 and 12248 also move differently.
    for seed in [786, 3529, 6999, 12248] {
        replay(seed, Last::Mesh);
    }
}

#[test]
fn every_final_edit_restores_to_the_same_motion() {
    for last in [
        Last::Replace,
        Last::Fixed,
        Last::Filter,
        Last::Mesh,
        Last::Add,
    ] {
        for seed in 1..=300 {
            replay(seed, last);
        }
    }
}
