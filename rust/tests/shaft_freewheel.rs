//! ChShaftsFreewheel against the compiled class (src/tests/rust/shaft-freewheel.sh): four ratchets that run free, engage
//! on a tooth, drag the second shaft and run free again, two that are set past their tooth and recover at 0.6 rad/s, and
//! one that starts on a tooth that the compiled floor loses; every getter of the class at each sampled step.
//! Tolerances: the train stops its projected sweeps at 1e-10 rad/s per step and the C++ PSOR at 1e-15, over 1200 steps of
//! 1e-3 s: angles, speeds and angle queries take 1e-10 rad and the reactions (impulses over the step) 1e-7 N m. Tooth
//! indices, flags, the step, the phase and the row count are exact.
use chrono_rs::shaft::{advance, ratcheting_step, FreewheelState, Link, Shaft};
use std::f64::consts::TAU;

const DT: f64 = 1e-3;
const ANGLE: f64 = 1e-10;
const TORQUE: f64 = 1e-7;

fn rows() -> Vec<Vec<f64>> {
    include_str!("shaft-freewheel.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The two shafts and the freewheel of a case.
fn case(id: usize) -> ([Shaft; 2], Link) {
    let mut shafts = [2., 3.].map(|inertia| Shaft {
        inertia,
        ..Shaft::default()
    });
    shafts[0].speed = [1., -1., 1., 0.5, 1., -1., 0.][id];
    shafts[0].angle = if matches!(id, 3 | 6) { 0.3 } else { 0. };
    let (forward, pitch, phase) = match id {
        0 => (true, ratcheting_step(24).unwrap(), 0.),
        1 => (false, ratcheting_step(16).unwrap(), 0.05),
        2 => (true, 0., 0.),
        3 => (true, 0.5, -0.2),
        4 | 5 => (id == 4, ratcheting_step(24).unwrap(), 0.),
        _ => (true, 0.1, 0.1),
    };
    let add = if id == 6 {
        Link::freewheel_compiled
    } else {
        Link::freewheel
    };
    let link = add(0, 1, forward, pitch, phase, &shafts).unwrap();
    assert!(
        matches!(link, Link::Freewheel { forward: f, pitch: p, .. } if f == forward && p == pitch)
    );
    (shafts, link)
}

#[test]
fn freewheel_follows_the_compiled_class() {
    let rows = rows();
    assert_eq!(rows.len(), 7 * 122);
    let mut worst = [0_f64; 2];
    for id in 0..7 {
        let (mut shafts, link) = case(id);
        let mut links = [link];
        let (mut done, mut reaction) = (0, 0.);
        let sign = if matches!(id, 1 | 5) { -1. } else { 1. };
        for row in rows.iter().filter(|r| r[0] == id as f64) {
            assert_eq!(row.len(), 19);
            while done < row[1] as usize {
                let t = done as f64 * DT;
                if done == 500 && matches!(id, 4 | 5) {
                    shafts[0].angle -= sign * 0.4;
                }
                shafts[0].torque = sign * (40. * (TAU * t / 0.6).sin() - 10.);
                shafts[1].torque = -1.;
                reaction = advance(&mut shafts, &mut links, DT).unwrap()[0];
                done += 1;
            }
            let q = links[0].freewheel_query(&shafts).unwrap();
            let [r1, r2] = FreewheelState::reactions(reaction);
            let near = [
                (shafts[0].angle, row[3], 0),
                (shafts[1].angle, row[4], 0),
                (shafts[0].speed, row[5], 0),
                (shafts[1].speed, row[6], 0),
                (r1, row[7], 1),
                (r2, row[8], 1),
                (q.violation, row[9], 0),
                (q.max_reached, row[10], 0),
            ];
            for (i, (value, expected, kind)) in near.into_iter().enumerate() {
                let error = (value - expected).abs();
                worst[kind] = worst[kind].max(error);
                assert!(
                    error <= [ANGLE, TORQUE][kind],
                    "case {id} step {done} field {i}: {value} vs {expected}"
                );
            }
            let flag = |b: bool| f64::from(u8::from(b));
            let exact = [
                q.teeth_vane,
                flag(q.engaged),
                q.ratcheting_step,
                flag(q.jamming),
                flag(q.ratcheting),
                flag(q.free_forward),
                q.phase,
                FreewheelState::BILATERAL_CONSTRAINTS as f64,
            ];
            assert_eq!(exact[..], row[11..], "case {id} step {done}");
            assert!(!q.free);
        }
    }
    eprintln!("freewheel: angle {:e}, torque {:e}", worst[0], worst[1]);
}

// The default keeps the tooth at 0.3 rad that the compiled floor loses in case 6: A is pushed back and does not move,
// where the compiled wheel falls back by one tooth.
#[test]
fn the_default_holds_the_tooth_that_the_compiled_floor_loses() {
    let (start, compiled) = case(6);
    let default = Link::freewheel(0, 1, true, 0.1, 0.1, &start).unwrap();
    let relative = |link: Link| {
        let (mut shafts, mut links) = (start, [link]);
        shafts[1].fixed = true;
        for _ in 0..400 {
            shafts[0].torque = -10.;
            advance(&mut shafts, &mut links, DT).unwrap();
        }
        shafts[0].angle
    };
    assert!((relative(default) - 0.3).abs() < 1e-10);
    assert!((relative(compiled) - 0.2).abs() < 1e-10);
}

#[test]
fn queries_reject_other_links_and_bad_teeth() {
    let shafts = [Shaft::default(); 2];
    let gear = Link::Gear {
        a: 0,
        b: 1,
        ratio: 2.,
    };
    assert!(gear.freewheel_query(&shafts).is_none());
    assert!(ratcheting_step(0).is_none());
    assert_eq!(ratcheting_step(4), Some(TAU / 4.));
    let (_, wheel) = case(0);
    assert!(wheel.freewheel_query(&shafts[..1]).is_none());
}
