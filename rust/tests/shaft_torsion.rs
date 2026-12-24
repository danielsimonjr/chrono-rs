//! Backward Euler torsion coupling and shaft power balance.
use chrono_rs::shaft::{step, Link, MotorMode, Shaft};
use std::f64::consts::TAU;

const DT: f64 = 0.125;

fn shaft(inertia: f64) -> Shaft {
    Shaft {
        inertia,
        speed: 0.,
        angle: 0.,
        torque: 0.,
        fixed: false,
    }
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-8, "{actual} vs {expected}");
}

fn kinetic(shafts: &[Shaft]) -> f64 {
    shafts
        .iter()
        .map(|s| 0.5 * s.inertia * s.speed * s.speed)
        .sum()
}

#[test]
fn free_pair_balances_external_work_damping_and_backward_euler_energy_loss() {
    let mut shafts = [shaft(2.), shaft(3.)];
    shafts[0].angle = 2. * TAU + 0.75;
    shafts[1].angle = 0.25;
    shafts[0].speed = 1.;
    shafts[1].speed = -2.;
    shafts[0].torque = 3.;
    shafts[1].torque = -1.;
    let (k, c, rest) = (32., 2., 2. * TAU + 0.25);
    let link = Link::torsion(0, 1, k, c, rest, &shafts).unwrap();
    let initial = link.torsion_state(&shafts).unwrap();
    close(initial.twist, 0.25);
    close(initial.rate, 3.);
    close(initial.torque, -14.);
    close(initial.energy, 1.);
    close(initial.loss_power, 18.);
    for _ in 0..32 {
        let old = shafts;
        let start = link.torsion_state(&old).unwrap();
        let reaction = step(&mut shafts, &[link], DT).unwrap()[0];
        let end = link.torsion_state(&shafts).unwrap();
        let rate = shafts[0].speed - shafts[1].speed;
        close(end.rate, rate);
        close(end.twist, start.twist + DT * rate);
        close(end.torque, -k * end.twist - c * rate);
        close(reaction, end.torque);
        close(end.loss_power, c * rate * rate);
        close(end.energy, 0.5 * k * end.twist * end.twist);
        let mut work = 0.;
        // Multiplying each discrete momentum balance by its final
        // velocity leaves quadratic terms in the state increments.
        let mut numerical_loss = 0.5 * k * (end.twist - start.twist).powi(2);
        for i in 0..2 {
            let s = shafts[i];
            let dv = s.speed - old[i].speed;
            let torque = if i == 0 { reaction } else { -reaction };
            close(s.inertia * dv, DT * (s.torque + torque));
            work += DT * s.torque * s.speed;
            numerical_loss += 0.5 * s.inertia * dv * dv;
        }
        close(
            kinetic(&shafts) + end.energy + DT * end.loss_power + numerical_loss,
            kinetic(&old) + start.energy + work,
        );
    }
}

#[test]
fn pure_damper_dissipates_relative_motion_and_preserves_total_momentum() {
    let mut shafts = [shaft(2.), shaft(2.)];
    shafts[0].speed = 5.;
    shafts[1].speed = -1.;
    let link = Link::torsion(0, 1, 0., 8., 17., &shafts).unwrap();
    // Relative motion halves per step since dt*c*(1/Ia+1/Ib)=1.
    let mut rate = 6.;
    for _ in 0..6 {
        rate *= 0.5;
        close(step(&mut shafts, &[link], DT).unwrap()[0], -8. * rate);
        let state = link.torsion_state(&shafts).unwrap();
        close(state.rate, rate);
        close(state.energy, 0.);
        close(state.loss_power, 8. * rate * rate);
        close(shafts[0].speed + shafts[1].speed, 4.);
    }
}

#[test]
fn speed_motor_reacts_to_the_spring_and_damper_through_a_reversing_gear() {
    let mut shafts = [shaft(2.), shaft(1.), shaft(1.)];
    shafts[2].fixed = true;
    let links = [
        Link::motor(0, 2, MotorMode::Speed, 1., None, &shafts).unwrap(),
        Link::Gear {
            a: 0,
            b: 1,
            ratio: -2.,
        },
        Link::torsion(1, 2, 16., 3., 0., &shafts).unwrap(),
    ];
    // The first step accelerates both shafts to (1,-2), stretching the
    // spring by -1/4 rad. Subsequent reactions balance only the load.
    for expected in [[68., 26., 10.], [28., 14., 14.], [36., 18., 18.]] {
        let reactions = step(&mut shafts, &links, DT).unwrap();
        for (r, expected) in reactions.iter().zip(expected) {
            close(*r, expected);
        }
        close(shafts[0].speed, 1.);
        close(shafts[1].speed, -2.);
        close(
            links[2].torsion_state(&shafts).unwrap().torque,
            reactions[2],
        );
    }
}

#[test]
fn zero_coefficients_leave_the_other_links_and_reaction_indices_intact() {
    let mut shafts = [shaft(1.); 3];
    shafts[0].speed = 2.;
    shafts[2].fixed = true;
    let links = [
        Link::torsion(0, 1, 0., 0., 4., &shafts).unwrap(),
        Link::torsion(1, 2, 64., 0., 1., &shafts).unwrap(),
    ];
    // With k*dt²=1 the grounded spring travels half the initial gap.
    let reactions = step(&mut shafts, &links, DT).unwrap();
    close(reactions[0], 0.);
    close(reactions[1], 32.);
    close(shafts[0].speed, 2.);
    close(shafts[1].angle, 0.5);
    let state = links[1].torsion_state(&shafts).unwrap();
    close(state.energy, 8.);
    close(state.loss_power, 0.);
}

#[test]
fn invalid_coefficients_ports_and_unrelated_links_are_rejected() {
    let shafts = [shaft(1.); 2];
    for (a, b, k, c, rest) in [
        (0, 0, 1., 0., 0.),
        (2, 1, 1., 0., 0.),
        (0, 2, 1., 0., 0.),
        (0, 1, -1., 0., 0.),
        (0, 1, 0., -1., 0.),
        (0, 1, f64::NAN, 0., 0.),
        (0, 1, 0., f64::INFINITY, 0.),
        (0, 1, 0., 0., f64::NAN),
    ] {
        assert!(Link::torsion(a, b, k, c, rest, &shafts).is_none());
    }
    let gear = Link::Gear {
        a: 0,
        b: 1,
        ratio: 1.,
    };
    assert!(gear.torsion_state(&shafts).is_none());
    let link = Link::torsion(0, 1, 1., 1., 0., &shafts).unwrap();
    assert!(link.torsion_state(&shafts[..1]).is_none());
}
