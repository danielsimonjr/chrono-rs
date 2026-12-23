//! Three-shaft constraints following ChShaftsPlanetary.
use chrono_rs::shaft::{step, Error, Link, Shaft};

const DT: f64 = 0.125;

fn shaft(inertia: f64, torque: f64) -> Shaft {
    Shaft {
        inertia,
        torque,
        angle: 0.,
        speed: 0.,
        fixed: false,
    }
}

fn planetary(a: usize, b: usize, c: usize, ratios: [f64; 3]) -> Link {
    Link::Planetary { a, b, c, ratios }
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-8, "{actual} vs {expected}");
}

#[test]
fn differential_splits_torque_equally_between_unequal_inertias() {
    let mut shafts = [shaft(2., 20.), shaft(1., 0.), shaft(3., 0.)];
    let ratios = [2., -1., -1.];
    let link = planetary(0, 1, 2, ratios);
    // 2*w_carrier = w_left + w_right. The common output torque is 6 Nm,
    // giving accelerations of 6 and 2 and a carrier acceleration of 4.
    for n in 1..=8 {
        let old = shafts;
        let torques = step(&mut shafts, &[link], DT).unwrap();
        close(torques[0], -6.);
        let mut power = 0.;
        for (i, acceleration) in [4., 6., 2.].iter().enumerate() {
            let port = shafts[i];
            close(port.speed, n as f64 * DT * acceleration);
            close(port.angle, old[i].angle + DT * port.speed);
            let reaction = ratios[i] * torques[0];
            close(
                port.inertia * (port.speed - old[i].speed) / DT,
                port.torque + reaction,
            );
            power += reaction * port.speed;
        }
        close(power, 0.);
    }
}

#[test]
fn gear_differential_and_slipping_brake_share_the_same_solve() {
    let mut shafts = [
        shaft(2., 32.),
        shaft(1., 0.),
        shaft(1., 0.),
        shaft(1., 0.),
        shaft(1., 0.),
    ];
    shafts[4].fixed = true;
    let links = [
        Link::Gear {
            a: 0,
            b: 1,
            ratio: -2.,
        },
        planetary(1, 2, 3, [2., -1., -1.]),
        Link::Clutch {
            a: 2,
            b: 4,
            capacity: 4.,
            modulation: 0.5,
        },
    ];
    // A 2 Nm brake on the left axle makes the outputs turn at different
    // speeds while the carrier still runs at -2 times the input speed.
    let reactions = step(&mut shafts, &links, DT).unwrap();
    assert_eq!(reactions.len(), 3);
    for (r, expected) in reactions.iter().zip([14., 5., 2.]) {
        close(*r, expected);
    }
    for (port, accel) in shafts.iter().zip([2., -4., -3., -5., 0.]) {
        close(port.speed, DT * accel);
    }
}

#[test]
fn fixed_ports_override_initial_speeds_and_allow_zero_ratio_on_idle_port() {
    let mut shafts = [shaft(1., 0.), shaft(2., 0.), shaft(1., 0.)];
    shafts[0].fixed = true;
    shafts[0].angle = 1.25;
    shafts[0].speed = 50.;
    shafts[1].speed = 3.;
    let link = planetary(0, 1, 2, [3., 1., 2.]);
    // With port A locked, w_B + 2*w_C = 0. The inverse effective
    // inertia is 1/2 + 4 = 4.5, giving a -2/3 N m s impulse.
    let reaction = step(&mut shafts, &[link], DT).unwrap();
    close(reaction[0] * DT, -2. / 3.);
    // A fixed ChShaft is not in the state (ChAssembly.cpp:713, :886): it keeps its angle and its stored speed.
    close(shafts[0].angle, 1.25);
    close(shafts[0].speed, 50.);
    close(shafts[1].speed, 8. / 3.);
    close(shafts[2].speed, -4. / 3.);
    shafts[1].fixed = true;
    let idle = planetary(0, 1, 2, [1., -1., 0.]);
    // The two participating ports are grounded. The free port must
    // coast, without producing a singular zero-inverse-mass row.
    let reactions = step(&mut shafts, &[idle], DT).unwrap();
    close(reactions[0], 0.);
    close(shafts[2].speed, -4. / 3.);
    let reactions = step(&mut shafts, &[link], DT).unwrap();
    close(reactions[0] * DT, 2. / 3.);
    close(shafts[2].speed, 0.);
    shafts[2].fixed = true;
    assert_eq!(step(&mut shafts, &[link], DT).unwrap(), [0.]);
}

#[test]
fn invalid_ports_or_coefficients_leave_all_shafts_untouched() {
    let valid = planetary(0, 1, 2, [2., -1., -1.]);
    let ratios = [1., 1., 1.];
    let initial = [shaft(1., 2.), shaft(2., -3.), shaft(3., 1.)];
    for bad in [
        planetary(0, 0, 2, ratios),
        planetary(0, 1, 0, ratios),
        planetary(0, 1, 1, ratios),
        planetary(3, 1, 2, ratios),
        planetary(0, 3, 2, ratios),
        planetary(0, 1, 3, [1., 1., 0.]),
        planetary(0, 1, 2, [0.; 3]),
        planetary(0, 1, 2, [0., -0., 1.]),
        planetary(0, 1, 2, [1., f64::NAN, 2.]),
        planetary(0, 1, 2, [1., 2., f64::INFINITY]),
    ] {
        let mut shafts = initial;
        assert_eq!(
            step(&mut shafts, &[valid, bad], DT),
            Err(Error::InvalidLink(1))
        );
        assert_eq!(shafts, initial);
    }
}
