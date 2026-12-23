//! Live ChShaftsThermalEngine and ChShaftsTorqueConverter maps.
//! The independent C++ oracle is src/tests/rust/shaft-power.sh.
use chrono_rs::shaft::{
    checkpoint::{load, save_train, Train},
    converter::Converter,
    engine::Engine,
    Shaft,
};
const DT: f64 = 1. / 128.;
fn scene(trial: usize) -> Train {
    let rotor = |inertia, speed| Shaft {
        inertia,
        speed,
        ..Shaft::default()
    };
    let mut engine = Engine::new([0, 2]);
    assert_eq!(engine.torque, [[0., 0.]]);
    assert_eq!(engine.throttle, 1.);
    assert!(engine.set_torque_curve(vec![[-12., -3.], [0., 10.], [8., 16.], [16., 0.]]));
    assert!(engine.set_loss_curve(vec![[-8., 2.], [0., 0.], [16., -4.]]));
    let mut c = Converter::new([0, 1, 2]);
    assert_eq!(c.capacity, [[0., 0.9]]);
    assert_eq!(c.torque_ratio, c.capacity);
    assert!(c.set_capacity_curve(vec![[0., 4.], [0.5, 5.], [1., 8.]]));
    assert!(c.set_torque_ratio_curve(vec![[0., 2.], [0.5, 1.5], [1., 1.]]));
    let mut t = Train {
        shafts: vec![
            rotor(2., if trial == 0 { 10. } else { -2. }),
            rotor(1., if trial == 0 { 2. } else { 10. }),
            rotor(4., 2.),
        ],
        engines: vec![engine],
        converters: vec![c],
        ..Train::default()
    };
    for i in 0..3 {
        t.track_shaft(i).unwrap();
    }
    t
}
fn controls(t: &mut Train, trial: usize, n: usize) {
    let c = &mut t.converters[0];
    let e = &mut t.engines[0];
    assert!(match n {
        13 => c.set_torque_ratio_curve(vec![[0., 2.25], [0.75, 1.125], [1., 1.]]),
        25 => c.set_capacity_curve(vec![[0., 3.5], [0.25, 5.], [1., 7.]]),
        37 => e.set_torque_curve(vec![[-8., 2.], [0., 12.], [16., 4.]]),
        49 => e.set_loss_curve(vec![[-12., 3.], [0., 0.], [12., -6.]]),
        97 => e.set_loss_curve(vec![]),
        _ => true,
    });
    assert!(e.set_throttle([0.75, 0., 0.5, 1.][(n - 1) / 32]));
    t.shafts[0].torque = match n {
        1..=32 if trial == 1 => 48.,
        1..=32 => 10.,
        33..=80 => -64.,
        _ => 64.,
    };
    t.shafts[1].torque = match n {
        1..=48 => 40.,
        49..=96 => -64.,
        _ => 16.,
    };
    t.shafts[2].torque = if n <= 64 { 8. } else { -8. };
}
#[test]
fn thermal_engine_and_converter_follow_the_moving_block() {
    let mut rows = include_str!("shaft-power.csv").lines();
    let mut warnings = [0; 4];
    for trial in 0..2 {
        let mut t = scene(trial);
        for n in 1..=128 {
            controls(&mut t, trial, n);
            // Solver samples incoming speeds. Public reactions update after the step.
            let before = t.shafts.clone();
            let [drive, block] = t.engines[0].evaluate(&before).unwrap().reactions();
            let mut load = t.converters[0].evaluate(&before).unwrap().torques;
            load[0] += drive;
            load[2] += block;
            t.step(DT).unwrap();
            let mut actual = vec![trial as f64, n as f64, n as f64 * DT, t.engines[0].throttle];
            actual.extend(t.shafts.iter().map(|s| s.torque));
            for (i, s) in t.shafts.iter().enumerate() {
                let impulse = (s.torque + load[i]) * DT;
                assert!((s.inertia * (s.speed - before[i].speed) - impulse).abs() < 1e-12);
                actual.extend([s.angle, s.speed, t.motion[&i].acceleration]);
            }
            let e = t.engines[0].evaluate(&t.shafts).unwrap();
            let c = t.converters[0].evaluate(&t.shafts).unwrap();
            warnings[2 * usize::from(c.reverse_flow) + usize::from(c.wrong_direction)] += 1;
            actual.extend([
                e.speed,
                e.drive,
                -e.drive,
                e.loss,
                -e.loss,
                f64::from(e.backward),
                c.speed_ratio,
                c.slippage(),
            ]);
            actual.extend(c.torques);
            actual.extend([f64::from(c.reverse_flow), f64::from(c.wrong_direction)]);
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(actual.len(), row.len());
            for (i, (got, want)) in actual.into_iter().zip(row).enumerate() {
                assert!(
                    (got - want).abs() < 1e-9,
                    "trial {trial} step {n} column {i} {got} != {want}"
                );
            }
            let copy = load_train(&t);
            assert_eq!(copy.engines, t.engines);
            assert_eq!(copy.converters, t.converters);
            t = copy;
        }
    }
    assert!(warnings.into_iter().all(|n| n > 0));
    assert!(rows.next().is_none());
}
fn load_train(t: &Train) -> Train {
    load(&save_train(t).unwrap()).unwrap()
}
#[test]
fn invalid_live_maps_do_not_mutate_the_train() {
    let mut t = scene(0);
    let bytes = save_train(&t).unwrap();
    let e = &mut t.engines[0];
    assert!(!e.set_throttle(-0.1));
    assert!(!e.set_torque_curve(vec![]));
    assert!(!e.set_loss_curve(vec![[0., 1.], [0., 2.]]));
    let c = &mut t.converters[0];
    assert!(!c.set_capacity_curve(vec![[0., 0.]]));
    assert!(!c.set_torque_ratio_curve(vec![[0., f64::NAN]]));
    // Negative at the speed ratio 1, between the points 0 and 1.5: the converter would read it.
    assert!(!c.set_capacity_curve(vec![[0., 1.], [1.5, -1.]]));
    assert_eq!(save_train(&t).unwrap(), bytes);
}
