//! Compare FMI communication points with the independent Chrono spindle assembly.
use chrono_rs::fmi2::{Phase, VehicleDrive, VARIABLES};

#[test]
fn chrono_driveline_exchange() {
    let mut d = VehicleDrive::instantiate();
    d.setup_experiment(0., Some(0.064)).unwrap();
    d.enter_initialization_mode().unwrap();
    d.set_real(&[(0, 0.001)]).unwrap();
    d.exit_initialization_mode().unwrap();
    let rows = include_str!("fmi-drive.csv").lines();
    assert_eq!(rows.clone().count(), 64);
    for (i, row) in rows.enumerate() {
        let a: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(a.len(), VARIABLES.len());
        let batch: Vec<_> = (1..=5).map(|j| (j, a[j as usize])).collect();
        d.set_real(&batch).unwrap();
        d.do_step(i as f64 * 0.001, 0.001).unwrap();
        assert!((d.time() - a[0]).abs() < 1e-14);
        for (id, &expected) in a.iter().enumerate().skip(1) {
            let actual = d.get_real(id as u32).unwrap();
            assert!(
                (actual - expected).abs() < 1e-8,
                "{i} {} {actual} vs {expected}",
                VARIABLES[id]
            );
        }
    }
    assert!(d.get_real(6).unwrap() < 0.);
    assert!(d.do_step(d.time(), 0.001).is_none());
    d.terminate().unwrap();
    assert_eq!(d.phase(), Phase::Terminated);
}

#[test]
fn lifecycle_and_held_inputs() {
    let mut d = VehicleDrive::default();
    assert!(d.exit_initialization_mode().is_none());
    assert!(d.do_step(0., 0.001).is_none());
    assert!(d.terminate().is_none());
    assert!(d.set_real(&[(0, 0.)]).is_none());
    assert!(d.setup_experiment(1., Some(0.)).is_none());
    d.setup_experiment(1., None).unwrap();
    assert!(d.setup_experiment(1., None).is_none());
    d.enter_initialization_mode().unwrap();
    assert!(d.enter_initialization_mode().is_none());
    assert!(d.set_real(&[(1, 5.), (6, 3.)]).is_none());
    assert_eq!(d.get_real(1), Some(0.));
    assert!(d.get_real(11).is_none());
    d.set_real(&[(1, 100.)]).unwrap();
    d.exit_initialization_mode().unwrap();
    assert!(d.set_real(&[(0, 1e-4)]).is_none());
    assert!(d.set_real(&[(1, f64::NAN)]).is_none());
    for (t, h) in [
        (0., 0.001),
        (1., 0.),
        (1., -1.),
        (1., f64::INFINITY),
        (1., 5.),
    ] {
        assert!(d.do_step(t, h).is_none());
    }
    assert_eq!(d.time(), 1.);
    assert_eq!(d.get_real(6), Some(0.));
    let mut split = d.clone();
    d.do_step(1., 0.0025).unwrap();
    for h in [0.001, 0.001, 0.0005] {
        split.do_step(split.time(), h).unwrap();
    }
    for id in 6..=10 {
        assert!((split.get_real(id).unwrap() - d.get_real(id).unwrap()).abs() < 1e-12);
    }
    d.terminate().unwrap();
    assert!(d.do_step(d.time(), 0.001).is_none());
    assert!(d.set_real(&[(1, 0.)]).is_none());
    d.reset();
    assert_eq!(d.time(), 0.);
    assert_eq!(d.get_real(6), Some(0.));
    assert_eq!(d.get_real(1), Some(0.));
    assert_eq!(d.phase(), Phase::Instantiated);
    d.enter_initialization_mode().unwrap();
    d.exit_initialization_mode().unwrap();
    assert_eq!(d.phase(), Phase::Step);
}

#[test]
fn experiment_clock_cannot_skip_a_step_or_advance_after_stop() {
    let mut d = VehicleDrive::instantiate();
    let h = 0.001;
    for start in [0., 1e12] {
        d.setup_experiment(start, Some(start + h)).unwrap();
        d.enter_initialization_mode().unwrap();
        d.exit_initialization_mode().unwrap();
        d.set_real(&[(1, 80.)]).unwrap();
        assert!(d.do_step(start + h, h).is_none());
        assert_eq!(d.time(), start);
        assert_eq!(d.get_real(6), Some(0.));
        d.do_step(start, h).unwrap();
        let speed = d.get_real(6);
        for dt in [h, 1e-16] {
            assert!(d.do_step(start + h, dt).is_none());
            assert_eq!(d.time(), start + h);
            assert_eq!(d.get_real(6), speed);
        }
        d.reset();
    }
}
