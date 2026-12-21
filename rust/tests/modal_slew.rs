//! Full FE branch from utest_MOD_slewing_beam, regenerated with modal-slew.sh.
use chrono_rs::slew::SlewingBeam;

#[test]
fn full_order_tip_and_motor_match_chrono_over_spinup_and_steady_motion() {
    let samples = SlewingBeam::default().simulate(0.01, 2500).unwrap();
    let mut rows = include_str!("modal-slew.csv").lines();
    assert_eq!(samples.len(), 2501);
    let mut peak = [[0_f64; 4]; 2];
    let mut error = peak;
    for s in samples {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 6);
        assert_eq!(s.time, row[0]);
        assert!(row[3].abs() < 1e-9);
        if s.time >= 15. {
            assert!((s.hub_angle - (s.time - 7.5)).abs() < 1e-13);
        }
        for window in 0..=usize::from(s.time >= 15.) {
            for (j, (a, b)) in [s.axial, s.transverse, s.rotation, s.torque]
                .into_iter()
                .zip([row[1], row[2], row[4], row[5]])
                .enumerate()
            {
                assert!(a.is_finite() && b.is_finite());
                peak[window][j] = peak[window][j].max(b.abs());
                error[window][j] = error[window][j].max((a - b).abs());
            }
        }
    }
    assert!(rows.next().is_none());
    // Chrono's alpha=0 motor has alternating roundoff noise even in steady
    // motion. Check it against the peak torque in each time window.
    for k in 0..2 {
        for (j, tol) in [1e-5, 1e-4, 1e-4, 0.01].into_iter().enumerate() {
            let relative = error[k][j] / peak[k][j];
            assert!(
                relative < tol,
                "window {k}, channel {j}, peak-relative error {relative}"
            );
        }
    }
}
#[test]
fn reverse_spin_and_hub_inertia() {
    let beam = SlewingBeam {
        elements: 6,
        length: 6.,
        spinup: 0.5,
        speed: 0.25,
        ..Default::default()
    };
    let step = 0.005;
    let run = |b: SlewingBeam| b.simulate(step, 125).unwrap();
    let regular = run(beam);
    let reverse = run(SlewingBeam {
        speed: -beam.speed,
        ..beam
    });
    let light = run(SlewingBeam {
        hub_inertia: 0.,
        ..beam
    });
    for ((a, b), c) in regular.iter().zip(reverse).zip(&light) {
        assert!((a.axial - b.axial).abs() < 1e-11);
        assert!((a.transverse + b.transverse).abs() < 1e-11);
        assert!((a.rotation + b.rotation).abs() < 1e-11);
        assert!((a.torque + b.torque).abs() < 1e-9);
        assert_eq!(a.transverse, c.transverse);
    }
    // The prescribed angle fixes hub acceleration independently of the beam.
    let acceleration = 4. * regular[1].hub_angle / (step * step);
    assert!((regular[1].torque - light[1].torque - beam.hub_inertia * acceleration).abs() < 1e-9);
}
#[test]
fn reject_bad_or_excessive_runs() {
    let b = SlewingBeam::default();
    assert!(b.simulate(f64::NAN, 1).is_none());
    assert!(b.simulate(0.01, 65536).is_none());
    assert!(b.simulate(0.01, usize::MAX).is_none());
    assert!(SlewingBeam { elements: 0, ..b }.simulate(0.01, 1).is_none());
    assert!(SlewingBeam {
        mass_per_length: -1.,
        ..b
    }
    .simulate(0.01, 1)
    .is_none());
}
