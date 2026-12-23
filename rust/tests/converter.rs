//! Explicit ChShaftsTorqueConverter loads coupled to a shaft train.
use chrono_rs::shaft::{
    checkpoint::{load, save_train, Train},
    converter::Converter,
    Link, Shaft,
};

const DT: f64 = 0.125;

fn shaft(inertia: f64, speed: f64) -> Shaft {
    Shaft {
        inertia,
        speed,
        torque: 0.,
        angle: 0.,
        fixed: false,
    }
}

fn converter() -> Converter {
    Converter {
        shafts: [0, 1, 2],
        capacity: vec![[0., 1.], [1., 3.]],
        torque_ratio: vec![[0., 3.], [1., 1.]],
    }
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
}

#[test]
fn relative_speed_controls_maps_and_all_three_port_torques_balance() {
    let mut shafts = [shaft(4., 8.), shaft(2., 5.), shaft(1., 2.)];
    let tc = converter();
    let state = tc.evaluate(&shafts).unwrap();
    // Relative speeds 6 and 3 select K=2 and TR=2. Chrono uses
    // absolute impeller speed 8 for the squared capacity term.
    close(state.speed_ratio, 0.5);
    assert!(!state.reverse_flow && !state.wrong_direction);
    assert_eq!(state.torques, [-16., 32., -16.]);

    shafts[1].speed = 11.;
    let reverse = tc.evaluate(&shafts).unwrap();
    assert!(reverse.reverse_flow && !reverse.wrong_direction);
    // A 1.5 speed ratio reflects to 0.5 for the capacity map. The
    // converter acts like a clutch in reverse flow regardless of TR.
    assert_eq!(reverse.torques, [16., -16., 0.]);
    shafts[1].speed = 1.;
    let stall = tc.evaluate(&shafts).unwrap();
    assert!(!stall.reverse_flow);
    assert_eq!(stall.torques, [-64., 192., -128.]);
    shafts[0].speed = 1.;
    let backwards = tc.evaluate(&shafts).unwrap();
    assert!(backwards.wrong_direction);
    assert_eq!(backwards.torques, [0.; 3]);
}

#[test]
fn shared_converters_sample_the_same_initial_speeds_and_conserve_momentum() {
    let mut train = Train {
        shafts: vec![shaft(4., 8.), shaft(2., 5.), shaft(1., 2.)],
        converters: vec![converter(), converter()],
        ..Train::default()
    };
    train.step(DT).unwrap();
    for (s, v) in train.shafts.iter().zip([7., 9., -2.]) {
        close(s.speed, v);
        close(s.angle, DT * v);
        assert_eq!(s.torque, 0.);
    }
    close(train.shafts.iter().map(|s| s.speed * s.inertia).sum(), 44.);
    assert!(train.reactions.is_empty());
}

fn geared() -> Train {
    let mut train = Train {
        shafts: vec![shaft(4., 8.), shaft(2., 4.), shaft(1., 0.), shaft(1., -8.)],
        converters: vec![converter()],
        links: vec![Link::Gear {
            a: 1,
            b: 3,
            ratio: -2.,
        }],
        ..Train::default()
    };
    train.shafts[0].torque = 8.;
    train.shafts[1].torque = -2.;
    train.shafts[2].fixed = true;
    train
}

#[test]
fn turbine_torque_drives_the_gear_and_checkpoint_resumes_with_persistent_loads() {
    let mut train = geared();
    train.step(DT).unwrap();
    // The turbine has 32 - 2 = 30 Nm and reflected inertia 2+4=6.
    let expected = [8. - 2. * DT, 4. + 5. * DT, 0., -8. - 10. * DT];
    for ((s, v), load) in train.shafts.iter().zip(expected).zip([8., -2., 0., 0.]) {
        close(s.speed, v);
        close(s.angle, DT * v);
        assert_eq!(s.torque, load);
    }
    assert_eq!(train.reactions.len(), 1);
    close(train.reactions[0], 10.);
    let bytes = save_train(&train).unwrap();
    let mut restored = load(&bytes).unwrap();
    assert_eq!(restored.converters.len(), 1);
    assert_eq!(restored.converters[0].capacity, converter().capacity);
    assert_eq!(
        restored.converters[0].torque_ratio,
        converter().torque_ratio
    );
    for _ in 0..3 {
        train.step(DT).unwrap();
        restored.step(DT).unwrap();
        assert_eq!(restored.shafts, train.shafts);
        assert_eq!(restored.reactions, train.reactions);
        assert_eq!(train.shafts[0].torque, 8.);
        assert_eq!(train.shafts[1].torque, -2.);
    }
}

#[test]
fn failed_steps_preserve_positions_applied_torques_and_prior_reactions() {
    let mut train = geared();
    train.step(DT).unwrap();
    let before = save_train(&train).unwrap();
    let mut bad = converter();
    bad.shafts[2] = 99;
    train.converters.push(bad);
    assert!(train.step(DT).is_err());
    assert!(save_train(&train).is_none());
    train.converters.pop();
    assert_eq!(save_train(&train).unwrap(), before);
    // Fail after torque evaluation during shaft angle integration.
    let mut extra = shaft(1., f64::MAX);
    extra.angle = f64::MAX;
    train.shafts.push(extra);
    assert!(train.step(DT).is_err());
    train.shafts.pop();
    assert_eq!(save_train(&train).unwrap(), before);
}

#[test]
fn port_ids_and_curve_domains_are_checked_even_for_unused_knots() {
    let shafts = [shaft(1., 6.), shaft(1., 0.), shaft(1., 0.)];
    for ids in [[0, 0, 2], [0, 1, 1], [2, 1, 2], [0, 1, 3]] {
        let tc = Converter {
            shafts: ids,
            ..converter()
        };
        assert!(tc.evaluate(&shafts).is_none());
    }
    // Points outside the speed ratios 0 to 1 are valid: ChFunctionInterp takes any
    // increasing abscissas, and FMTV_AutomaticTransmissionShafts gives its map in rad/s.
    for outside in [vec![[-0.1, 1.]], vec![[1.1, 1.]]] {
        let tc = Converter {
            capacity: outside.clone(),
            torque_ratio: outside,
            ..converter()
        };
        assert!(tc.evaluate(&shafts).is_some());
    }
    for bad in [
        vec![],
        vec![[-1., -2.], [0.5, 1.]],
        vec![[0., 1.], [1.5, -1.]],
        vec![[0., 1.], [0., 2.]],
        vec![[0., 1.], [0.9, 1.], [0.8, 2.]],
        vec![[f64::NAN, 2.]],
        vec![[0., 1.], [1., f64::INFINITY]],
        vec![[0., -1.]],
    ] {
        let tc = Converter {
            capacity: bad.clone(),
            ..converter()
        };
        assert!(tc.evaluate(&shafts).is_none());
        let tc = Converter {
            torque_ratio: bad,
            ..converter()
        };
        assert!(tc.evaluate(&shafts).is_none());
    }
    let mut tc = Converter {
        capacity: vec![[0., 2.]],
        torque_ratio: vec![[0., 0.]],
        ..converter()
    };
    assert_eq!(tc.evaluate(&shafts).unwrap().torques, [-9., 0., 9.]);
    tc.capacity[0][1] = 0.;
    assert!(tc.evaluate(&shafts).is_none());
}
