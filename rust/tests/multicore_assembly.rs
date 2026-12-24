//! Replays src/tests/rust/multicore-assembly.sh with `SystemNsc`: two boxes
//! rotating in plane, a tilted box contact, three boxes squeezed with a
//! falling sphere in the SPINNING layout, and two skew edges that approach
//! each other, each a compiled ChSystemMulticoreNSC run of free bodies with
//! full inertia tensors and changing contact manifolds.
#[path = "common/multicore_replay.rs"]
mod replay;

use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::system::SystemNsc;
use chrono_rs::multicore_contact::Mode;
use replay::{
    body, compare, contact_columns, cuboid, material, normalized, omega_parent, push, rotate,
    sphere, system,
};

/// Largest absolute difference of any column (N, N·m, m, m/s, rad/s,
/// N·s), declared before the comparison; it leaves room for the rounding
/// of `GetAngVelParent`, formed here as R ω of the body-frame value.
const TOL: f64 = 1e-12;
const DT: f64 = 1. / 256.;

fn scene(id: usize) -> SystemNsc {
    let spinning = id == 2;
    let mode = if spinning {
        Mode::Spinning
    } else {
        Mode::Sliding
    };
    let mut sys = system(mode, if spinning { 12 } else { 0 });
    let mat = material(1. / 64.);
    let boxes = if spinning { 3 } else { 2 };
    for i in 0..boxes {
        let mut q = (1., 0., 0., 0.);
        let (mut p, mut v, mut w, mut half) = (
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::new(1.25, 1., 0.125),
        );
        if i == 0 {
            match id {
                0 => half = Vec3::new(0.5, 0.5, 0.125),
                2 => w = Vec3::new(0.125, -0.25, 0.5),
                3 => {
                    half = Vec3::new(0.875, 0.125, 0.125);
                    q = (16., 3., 0., 0.);
                    w = Vec3::new(-0.125, 0., -0.25);
                }
                _ => {}
            }
        } else if i == 1 {
            p = Vec3::new(0.125, -0.125, 0.4375);
            half = Vec3::new(0.5, 0.375, 0.25);
            v = Vec3::new(-0.25, 0.125, -1.25);
            match id {
                0 => {
                    p = Vec3::new(0., 0., 0.265625);
                    half = Vec3::new(0.5, 0.5, 0.125);
                    q = (8., 0., 0., 1.);
                }
                1 => {
                    q = (32., 0., 1., 0.);
                    w = Vec3::new(0., 0.5, 0.);
                }
                2 => {
                    q = (64., 1., -1., 1.);
                    p.z = 0.40625;
                    w = Vec3::new(0.25, -0.5, 0.625);
                }
                _ => {
                    p = Vec3::new(0.125, -0.0625, 0.375);
                    half = Vec3::new(0.125, 0.875, 0.125);
                    q = (16., 0., -3., 1.);
                    w = Vec3::new(0.25, -0.125, 0.5);
                }
            }
        } else {
            half = Vec3::new(0.375, 0.5, 0.25);
            p = Vec3::new(-0.25, 0.25, -0.40625);
            v = Vec3::new(0.125, 0., 1.25);
            q = (32., 0., -1., 1.);
            w = Vec3::new(0.375, 0.25, 0.);
        }
        let k = i as f64;
        let moments = Vec3::new(1.25 + 0.125 * k, 1.5, 1.875);
        let rot = normalized(q.0, q.1, q.2, q.3);
        let b = body(
            3. - 0.5 * k,
            moments,
            Vec3::new(0.09375, -0.125, 0.0625),
            p,
            rot,
            v,
            w,
        );
        sys.add_body(b, &[(cuboid(half), mat)]).unwrap();
    }
    if spinning {
        let ball = body(
            1.,
            Vec3::new(1., 1., 1.) * 0.025,
            Vec3::ZERO,
            Vec3::new(0.125, -0.125, 0.9375),
            Quat::IDENTITY,
            Vec3::new(0., 0.125, -1.875),
            Vec3::new(0.5, 1., 0.75),
        );
        sys.add_body(ball, &[(sphere(0.25), mat)]).unwrap();
    }
    sys
}

// The 18 columns of each contact: the lower and the higher body, the depth,
// the points on the lower and on the higher body, then the normal, force
// impulse and couple of [`contact_columns`].
fn columns(sys: &SystemNsc, spinning: bool) -> Vec<f64> {
    let base = contact_columns(sys, 0., spinning);
    let mut out = Vec::new();
    for (c, r) in sys.contacts().iter().zip(base.chunks(12)) {
        out.extend([r[1], r[0], r[2]]);
        let (a, b) = if c.bodies.0 < c.bodies.1 {
            (c.point_a, c.point_b)
        } else {
            (c.point_b, c.point_a)
        };
        push(&mut out, a);
        push(&mut out, b);
        out.extend(&r[3..]);
    }
    out
}

#[test]
fn rotating_boxes_and_changing_manifolds_follow_the_compiled_system() {
    let mut csv = include_str!("multicore-assembly.csv").lines();
    let (mut worst, mut rows, mut contacts) = (0_f64, 0, 0);
    for id in 0..4 {
        let mut sys = scene(id);
        let boxes = if id == 2 { 3 } else { 2 };
        for step in 1..=48 {
            let incoming: Vec<Quat> = sys.bodies().iter().map(|b| b.rotation()).collect();
            let report = sys.step(DT).unwrap();
            let expected: Vec<f64> = csv
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            let what = format!("scene {id} step {step}");
            assert_eq!(
                expected[..3],
                [id as f64, step as f64, report.contacts as f64],
                "{what}"
            );
            let forces = sys.contact_forces().unwrap();
            let mut got = Vec::new();
            for (i, b) in sys.bodies().iter().enumerate() {
                got.extend(&forces[6 * i..6 * i + 3]);
                let t = &forces[6 * i + 3..6 * i + 6];
                push(&mut got, rotate(incoming[i], Vec3::new(t[0], t[1], t[2])));
                push(&mut got, b.position());
                if i < boxes {
                    let r = b.rotation();
                    got.extend([r.w, r.x, r.y, r.z]);
                }
                push(&mut got, b.velocity());
                push(&mut got, omega_parent(b));
            }
            got.extend(columns(&sys, id == 2));
            compare(&got, &expected[3..], TOL, &what, &mut worst);
            rows += 1;
            contacts += report.contacts;
        }
    }
    assert_eq!(csv.next(), None);
    assert_eq!(rows, 192);
    assert!(contacts > 0);
    eprintln!("multicore assembly: {rows} rows, {contacts} contacts, largest error {worst:e}");
}

#[test]
fn contact_impulses_balance_the_momentum_of_the_pair() {
    // Scene 0, step 1: two boxes in contact and nothing else. The linear
    // momentum change of both boxes is the gravity impulse alone, because
    // the contact impulses cancel in pairs.
    let mut sys = scene(0);
    let momentum = |sys: &SystemNsc| {
        sys.bodies()
            .iter()
            .fold(Vec3::ZERO, |acc, b| acc + b.velocity() * b.mass())
    };
    let before = momentum(&sys);
    let report = sys.step(DT).unwrap();
    assert!(report.contacts > 0);
    let gravity = Vec3::new(0., 0., -10.) * (DT * (3. + 2.5));
    let change = momentum(&sys) - before - gravity;
    assert!(change.norm() < 1e-13, "{change:?}");
    let forces = sys.contact_forces().unwrap();
    let net = Vec3::new(
        forces[0] + forces[6],
        forces[1] + forces[7],
        forces[2] + forces[8],
    );
    assert!(net.norm() < 1e-11, "{net:?}");
}
