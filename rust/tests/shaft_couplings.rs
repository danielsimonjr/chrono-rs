//! Shaft couplings outside a step of the system, replayed against the compiled classes (src/tests/rust/shaft-couplings.sh):
//! the sizes that six couplings report, the row of ChShaftsFreewheel with VI, iterative and direct solvers over fourteen
//! steps of eight cases, and ChShaftsLoad with a law of its own at four states.
//!
//! Tolerance, relative above one: 1e-15 for the freewheel and the load, and 2e-7 for the matrices of the load, whose
//! differences of step 1e-8 magnify the last bit of the sine of a platform by 1e8 (measured 0 for all, native and Wasm).
use chrono_rs::shaft::{
    FreewheelSolver, Shaft, ShaftCoupling, ShaftShaftTorque, ShaftsLoad, SystemFreewheel,
};

const TOL: f64 = 1e-15;
const TOL_MATRIX: f64 = 2e-7;

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("shaft-couplings.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|v| v[0] == kind)
        .map(|v| v[1..].to_vec())
        .collect()
}

fn compare(got: &[f64], want: &[f64], tolerance: f64, what: &str) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}");
    got.iter().zip(want).fold(0., |worst: f64, (g, w)| {
        let e = (g - w).abs() / w.abs().max(1.);
        assert!(e <= tolerance, "{what}: {g} against {w}");
        worst.max(e)
    })
}

fn shaft(inertia: f64, angle: f64, speed: f64, fixed: bool) -> Shaft {
    Shaft {
        inertia,
        angle,
        speed,
        fixed,
        ..Shaft::default()
    }
}

#[test]
fn the_couplings_report_the_compiled_sizes() {
    let rows = rows(0.);
    assert_eq!(rows.len(), ShaftCoupling::ALL.len());
    for (row, coupling) in rows.iter().zip(ShaftCoupling::ALL) {
        let got = [
            coupling.num_affected_coords().map_or(-1., |n| n as f64),
            coupling.num_constraints_bilateral() as f64,
            coupling.num_coords_pos_level() as f64,
        ];
        assert_eq!(got, row[1..], "{coupling:?}");
    }
}

#[test]
fn the_freewheel_engages_and_releases_as_the_compiled_class() {
    let rows = rows(1.);
    assert_eq!(rows.len(), 8 * 14);
    let mut worst = 0f64;
    let mut seen = [0; 3];
    for (c, case) in rows.chunks(14).enumerate() {
        let v = &case[0];
        let (forward, dir) = (v[1] == 1., if v[1] == 1. { 1. } else { -1. });
        let mut wheel = SystemFreewheel::new(forward, v[2], v[3], true).unwrap();
        assert_eq!(wheel.record(), None);
        assert_eq!(
            wheel.bounds(),
            if forward { [0., 1e20] } else { [-1e20, 0.] }
        );
        for v in case {
            assert_eq!(v[0], c as f64);
            let solver = FreewheelSolver::ALL[v[4] as usize];
            let shafts = [
                shaft(v[5], v[10], v[12], false),
                shaft(v[6], v[11], v[13], v[7] == 1.),
            ];
            let before = wheel.is_free();
            let changed = wheel.setup(v[8], v[9], &shafts, solver).unwrap();
            assert_eq!(changed, before != wheel.is_free());
            let [j1, j2] = wheel.load_constraint_jacobians();
            let relative = v[10] - 0.01 * dir - v[11];
            let mut got = vec![
                f64::from(wheel.is_engaged()),
                f64::from(wheel.is_free()),
                wheel.record().unwrap(),
                wheel.reactions()[0],
                j1,
                j2,
                wheel.compliance(),
                wheel.int_load_constraint_c(relative, 2., false, 0.),
                wheel.int_load_constraint_c(relative, 2., true, 0.05),
                v[23],
            ];
            assert!(wheel.int_state_scatter_reactions(v[23]));
            let [r1, r2] = wheel.reactions();
            assert_eq!(r2, -r1);
            got.push(r1);
            worst = worst.max(compare(&got, &v[14..], TOL, &format!("case {c}")));
            // A refused state leaves the freewheel as it is.
            assert!(!wheel.int_state_scatter_reactions(f64::NAN));
            assert!(wheel.setup(v[8] + 1., -1., &shafts, solver).is_none());
            assert_eq!(wheel.reactions(), [r1, r2]);
            seen[usize::from(wheel.is_engaged()) + 2 * usize::from(wheel.is_free())] += 1;
        }
    }
    assert!(seen.iter().all(|&n| n > 10), "{seen:?}");
    eprintln!("freewheel: largest error {worst:.3e}");
}

// A record of 0.3 rad with teeth from 0.1 rad every 0.1 rad has reached the tooth at 0.3 rad. The compiled floor rounds below
// it and holds the tooth at 0.2 rad (ChShaftsFreewheel.cpp, GetLastTooth), so the wheel turns back a tooth.
#[test]
fn a_record_on_a_tooth_holds_that_tooth_by_default() {
    let shafts = [shaft(1., 0.3, -1., false), shaft(1., 0., 0., false)];
    let engaged = |quirks| {
        let mut wheel = SystemFreewheel::new(true, 0.1, 0.1, quirks).unwrap();
        wheel
            .setup(0., 1e-3, &shafts, FreewheelSolver::Direct)
            .unwrap();
        wheel.is_engaged()
    };
    assert_eq!([engaged(false), engaged(true)], [true, false]);
}

#[test]
fn a_freewheel_refuses_bad_parameters_and_shafts() {
    for (pitch, phase) in [(-0.1, 0.), (f64::NAN, 0.), (0.1, f64::INFINITY)] {
        assert!(SystemFreewheel::new(true, pitch, phase, false).is_none());
    }
    let mut wheel = SystemFreewheel::new(true, 0.1, 0., false).unwrap();
    let good = shaft(1., 0., 0., false);
    let solver = FreewheelSolver::Direct;
    for bad in [shaft(0., 0., 0., false), shaft(1., f64::NAN, 0., false)] {
        assert!(wheel.setup(0., 0.01, &[good, bad], solver).is_none());
        assert!(wheel.setup(0., 0.01, &[bad, good], solver).is_none());
    }
    assert!(wheel.setup(f64::NAN, 0.01, &[good, good], solver).is_none());
    assert_eq!(wheel.record(), None);
}

fn law(rotation: f64, speed: f64) -> f64 {
    -5. * rotation.sin() - 0.3 * speed * speed.abs()
}

struct Law;

impl ShaftShaftTorque for Law {
    fn compute_shaft_shaft_torque(&self, rel_rot: f64, rel_rot_dt: f64) -> f64 {
        law(rel_rot, rel_rot_dt)
    }
}

#[test]
fn a_load_with_its_own_law_follows_the_compiled_class() {
    let rows = rows(2.);
    assert_eq!(rows.len(), 4);
    let mut worst = 0f64;
    for v in &rows {
        let shafts = [shaft(1., v[1], v[3], false), shaft(1., v[2], v[4], false)];
        let load = ShaftsLoad::update(&Law, &shafts, true).unwrap();
        let values = [load.torque, load.q[0], load.q[1]];
        compare(&values, &v[5..8], TOL, "load");
        let matrices = [load.stiffness, load.damping];
        let values = matrices.as_flattened().as_flattened();
        worst = worst.max(compare(values, &v[8..], TOL_MATRIX, "matrices"));
        // By default the torque is the law at the state, not at the last difference.
        let load = ShaftsLoad::update(&law, &shafts, false).unwrap();
        let torque = law(v[1] - v[2], v[3] - v[4]);
        assert_eq!((load.torque, load.q), (torque, [torque, -torque]));
        assert!(v[3] == v[4] || torque != v[5]);
    }
    eprintln!("matrices: largest error {worst:.3e}");
    let shafts = [shaft(1., 0., 0., false); 2];
    assert!(ShaftsLoad::update(&|_: f64, _: f64| f64::NAN, &shafts, false).is_none());
    let far = [shaft(1., 1e308, 0., false), shaft(1., -1e308, 0., false)];
    assert!(ShaftsLoad::points(&far).is_none());
}
