//! One-way couplings and backlash following ChShaftsFreewheel.
use chrono_rs::shaft::{advance, Link, Shaft};

const DT: f64 = 0.125;

fn shaft(inertia: f64) -> Shaft {
    Shaft {
        inertia,
        angle: 0.,
        speed: 0.,
        torque: 0.,
        fixed: false,
    }
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-8, "{actual} vs {expected}");
}

#[test]
fn jamming_equalizes_speeds_only_when_relative_motion_is_blocked() {
    for sign in [1., -1.] {
        let mut shafts = [shaft(2.), shaft(3.)];
        shafts[1].speed = 5. * sign;
        let mut links = [Link::freewheel(0, 1, sign > 0., 0., 0., &shafts).unwrap()];
        let reaction = advance(&mut shafts, &mut links, DT).unwrap()[0];
        // Locking conserves angular momentum. The two shaft impulses
        // are +6 and -6 N m s for a forward freewheel, reversed otherwise.
        close(reaction, 48. * sign);
        close(shafts[0].speed, 3. * sign);
        close(shafts[1].speed, 3. * sign);
        shafts[0].torque = 8. * sign;
        shafts[1].torque = -12. * sign;
        close(advance(&mut shafts, &mut links, DT).unwrap()[0], 0.);
        close(shafts[0].speed, 3.5 * sign);
        close(shafts[1].speed, 2.5 * sign);
        let (record, gap) = links[0].freewheel_state(&shafts).unwrap();
        close(record, DT * sign);
        close(gap, 0.);
    }
}

#[test]
fn phased_ratchet_crosses_three_teeth_and_stops_at_the_last_tooth() {
    for sign in [1., -1.] {
        let mut shafts = [shaft(1.), shaft(2.)];
        shafts[1].fixed = true;
        shafts[1].angle = 1.5;
        shafts[0].angle = 1.5 + 0.375 * sign;
        shafts[0].speed = 12. * sign;
        let mut links = [Link::freewheel(0, 1, sign > 0., 0.5, 0.125 * sign, &shafts).unwrap()];
        let (record, gap) = links[0].freewheel_state(&shafts).unwrap();
        close(record, 0.375 * sign);
        close(gap, 0.25 * sign);
        close(advance(&mut shafts, &mut links, DT).unwrap()[0], 0.);
        let (record, gap) = links[0].freewheel_state(&shafts).unwrap();
        close(record, 1.875 * sign);
        close(gap, 0.25 * sign);
        // Back up part of the backlash freely. The record must not
        // follow the current relative angle on this return stroke.
        shafts[0].speed = -sign;
        close(advance(&mut shafts, &mut links, DT).unwrap()[0], 0.);
        let (record, gap) = links[0].freewheel_state(&shafts).unwrap();
        close(record, 1.875 * sign);
        close(gap, 0.125 * sign);
        // A free speed of -4 would pass through the tooth. Only the
        // remaining 1/8 rad is available in this 1/8 second step.
        shafts[0].speed = -4. * sign;
        close(advance(&mut shafts, &mut links, DT).unwrap()[0], 24. * sign);
        close(shafts[0].speed, -sign);
        close(shafts[0].angle - shafts[1].angle, 1.625 * sign);
        close(advance(&mut shafts, &mut links, DT).unwrap()[0], 8. * sign);
        close(shafts[0].speed, 0.);
        let (record, gap) = links[0].freewheel_state(&shafts).unwrap();
        close(record, 1.875 * sign);
        close(gap, 0.);
    }
}

#[test]
fn reversing_gear_transmits_stall_torque_then_overruns() {
    let mut shafts = [shaft(1.); 3];
    shafts[0].torque = 9.;
    shafts[2].fixed = true;
    let mut links = [
        Link::Gear {
            a: 0,
            b: 1,
            ratio: -2.,
        },
        Link::freewheel(1, 2, true, 0., 0., &shafts).unwrap(),
    ];
    let stalled = advance(&mut shafts, &mut links, DT).unwrap();
    close(stalled[0], 4.5);
    close(stalled[1], 4.5);
    close(shafts[0].speed, 0.);
    close(shafts[1].speed, 0.);
    // Reversing input torque releases the output. Inertia at the input
    // is 1 + (-2)^2 = 5 kg m^2.
    shafts[0].torque = -9.;
    let released = advance(&mut shafts, &mut links, DT).unwrap();
    close(released[1], 0.);
    close(shafts[0].speed, -9. * DT / 5.);
    close(shafts[1].speed, 18. * DT / 5.);
}

#[test]
fn failed_angle_update_cannot_commit_a_new_tooth_record() {
    let mut shafts = [shaft(1.); 3];
    shafts[1].fixed = true;
    shafts[0].speed = 6.;
    let mut links = [Link::freewheel(0, 1, true, 0.5, 0., &shafts).unwrap()];
    advance(&mut shafts, &mut links, DT).unwrap();
    let saved = shafts;
    let history = links[0].freewheel_state(&saved).unwrap();
    // A newly observed angle would advance the ratchet, but another
    // shaft overflows only when integrating the final velocities.
    shafts[0].angle += 2.;
    shafts[2].angle = f64::MAX;
    shafts[2].speed = f64::MAX;
    let before = shafts;
    assert!(advance(&mut shafts, &mut links, DT).is_err());
    assert_eq!(shafts, before);
    assert_eq!(links[0].freewheel_state(&saved).unwrap(), history);
    shafts = saved;
    shafts[0].speed = -4.;
    close(advance(&mut shafts, &mut links, DT).unwrap()[0], 16.);
    close(shafts[0].angle, 0.5);
}

#[test]
fn rejects_bad_shaft_indices_pitch_or_phase() {
    let shafts = [shaft(1.); 2];
    for (a, b, pitch, phase) in [
        (0, 0, 1., 0.),
        (0, 2, 1., 0.),
        (2, 1, 1., 0.),
        (0, 1, -1., 0.),
        (0, 1, f64::NAN, 0.),
        (0, 1, f64::INFINITY, 0.),
        (0, 1, 1., f64::NAN),
    ] {
        assert!(Link::freewheel(a, b, true, pitch, phase, &shafts).is_none());
    }
}
