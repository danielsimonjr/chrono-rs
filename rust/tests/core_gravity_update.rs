//! Gravity and mass changed between steps, replayed against `core-gravity-update.csv`
//! (src/tests/rust/core-gravity-update.sh) with [CompiledQuirks::cached_weight], and against the documented rule
//! (the current gravity and mass act in each step) by default.
use chrono_rs::{
    math::Vec3,
    physics::{Body, CompiledQuirks, Nsc, Smc, System},
};

/// Absolute tolerance. The free bodies are closed-form sums of g dt; the resting sphere of scene 2 goes through the
/// NSC contact solve, as the generator's ChSolverPSOR does.
const TOLERANCE: f64 = 1e-11;

struct Scene {
    sys: System,
    /// Indices of the two reported bodies; the second may not exist yet.
    first: usize,
    second: Option<usize>,
}

fn scene(kind: usize, cached: bool) -> Scene {
    let mut sys = System::new(Vec3::new(0., -10., 0.));
    sys.set_compiled_quirks(CompiledQuirks {
        cached_weight: cached,
        ..CompiledQuirks::default()
    });
    if kind == 1 {
        assert!(sys.set_nsc(None));
        assert!(sys.set_smc(Some(Smc::default())));
    } else {
        assert!(sys.set_nsc(Some(Nsc::default())));
    }
    sys.joint_solver = chrono_rs::joints::Solver::ChronoPsor;
    if kind == 2 {
        assert!(sys.set_nsc(Some(Nsc {
            restitution: 0.,
            ..Nsc::default()
        })));
        let mut floor =
            Body::cuboid(16_000., Vec3::new(0., -0.5, 0.), Vec3::new(4., 1., 4.)).unwrap();
        floor.fixed = true;
        sys.add_body(floor);
        let mut sphere = Body::new(1000., Vec3::new(0., 0.5, 0.)).unwrap();
        sphere.radius = 0.5;
        sphere.inertia = Vec3::new(1., 1., 1.) * (0.4 * 1000. * 0.25);
        let first = sys.add_body(sphere);
        let second = sys.add_body(Body::new(1., Vec3::new(5., 1., 0.)).unwrap());
        return Scene {
            sys,
            first,
            second: Some(second),
        };
    }
    let first = sys.add_body(Body::new(1., Vec3::new(0., 1., 0.)).unwrap());
    Scene {
        sys,
        first,
        second: None,
    }
}

/// One step of a scene with the changes of the generator after it.
fn step(s: &mut Scene, kind: usize, step: usize) {
    if kind == 3 && step == 4 {
        s.sys.force_update();
    }
    s.sys.step(0.1).unwrap();
}

fn after(s: &mut Scene, kind: usize, step: usize) {
    if step == 1 {
        s.sys.gravity = Vec3::new(0., -20., 0.);
    }
    if step == 3 {
        s.sys.gravity = Vec3::new(0., -5., 0.);
    }
    if kind == 4 && step == 3 {
        s.second = Some(
            s.sys
                .add_body(Body::new(3., Vec3::new(2., 1., 0.)).unwrap()),
        );
    }
    if kind == 4 && step == 4 {
        assert!(s.sys.body_mut(s.first).unwrap().set_mass(2.));
    }
}

fn values(s: &Scene) -> [f64; 6] {
    let b = &s.sys.bodies()[s.first];
    let (p2, v2) = s.second.map_or((0., 0.), |id| {
        let b = &s.sys.bodies()[id];
        (b.position.y, b.velocity.y)
    });
    let count = if s.second.is_some() { 2. } else { 1. };
    [s.sys.time(), count, b.position.y, b.velocity.y, p2, v2]
}

#[test]
fn cached_weights_replay_compiled_system() {
    let rows: Vec<Vec<f64>> = include_str!("core-gravity-update.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 30);
    let mut peak = 0f64;
    for kind in 0..5 {
        let mut s = scene(kind, true);
        for (index, row) in rows.iter().filter(|r| r[0] as usize == kind).enumerate() {
            let n = index + 1;
            assert_eq!(row[1] as usize, n);
            step(&mut s, kind, n);
            for (column, (g, e)) in values(&s).iter().zip(&row[2..]).enumerate() {
                let error = (g - e).abs();
                peak = peak.max(error);
                assert!(
                    error <= TOLERANCE,
                    "scene {kind} step {n} column {column}: {g} vs {e}"
                );
            }
            after(&mut s, kind, n);
        }
    }
    println!("largest error {peak:e}");
}

#[test]
fn default_applies_the_current_gravity_and_mass() {
    // Gravity of steps 1 to 6: -10, -20, -20, -5, -5, -5 m/s^2, so v = -1, -3, -5, -5.5, -6, -6.5 m/s. The body
    // added after step 3 falls at -5 m/s^2 from step 4; the mass change does not alter a free fall.
    for kind in [0, 1, 3, 4] {
        let mut s = scene(kind, false);
        let mut v = 0.;
        let mut v2 = 0.;
        for n in 1..=6 {
            step(&mut s, kind, n);
            let g = [-10., -20., -20., -5., -5., -5.][n - 1];
            v += g * 0.1;
            let got = values(&s);
            assert!(
                (got[3] - v).abs() < 1e-12,
                "scene {kind} step {n}: {} vs {v}",
                got[3]
            );
            if n >= 4 && kind == 4 {
                v2 += g * 0.1;
                assert!(
                    (got[5] - v2).abs() < 1e-12,
                    "scene {kind} step {n}: {} vs {v2}",
                    got[5]
                );
            }
            after(&mut s, kind, n);
        }
    }
}

#[test]
fn quirk_state_and_mass_rejection() {
    let mut s = scene(0, true);
    assert!(s.sys.compiled_quirks().cached_weight);
    // A checkpoint holds no cached weights: it is refused while the switch is on.
    assert!(s.sys.checkpoint().is_none());
    s.sys.set_compiled_quirks(CompiledQuirks::default());
    assert!(s.sys.checkpoint().is_some());
    let body = s.sys.body_mut(s.first).unwrap();
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(!body.set_mass(bad));
        assert_eq!(body.mass(), 1.);
    }
}
