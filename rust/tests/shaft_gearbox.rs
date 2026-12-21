//! Moving-truss ChShaftsGearbox and ChShaftsGearboxAngled. Regenerate
//! shaft-gearbox.csv with src/tests/rust/shaft-gearbox.sh.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::{checkpoint::Train, Shaft},
};

const DT: f64 = 1. / 128.;
const INERTIA: Vec3 = Vec3::new(2., 3., 4.);
const TORQUE: Vec3 = Vec3::new(0.5, -0.25, 1.);

fn scene(angled: bool) -> (Couplings, System, Train) {
    let mut world = System::new(Vec3::ZERO);
    let mut truss = Body::new(3., Vec3::ZERO).unwrap();
    truss.inertia = INERTIA;
    truss.orientation = Quat::new(0.8, 0., 0.6, 0.);
    truss.angular_velocity = Vec3::new(0.25, -0.125, 0.5);
    let slot = truss.add_accumulator().unwrap();
    assert!(truss.accumulate_torque(slot, TORQUE, true));
    world.add_body(truss);
    let shaft = |inertia, angle, speed| Shaft {
        inertia,
        angle,
        speed,
        torque: 0.,
        fixed: false,
    };
    let train = Train {
        shafts: vec![shaft(2., 0.375, 0.25), shaft(0.5, -0.125, -0.125)],
        ..Train::default()
    };
    let mut links = Couplings::default();
    let gear = Coupling::gearbox(0, 1, 0, Vec3::X, angled.then_some(Vec3::Y));
    assert_eq!(links.add(gear, &world, &train), Some(0));
    assert_eq!(links.gearbox_state(0, &world, &train).unwrap().power, None);
    (links, world, train)
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-10, "{a} vs {b}");
}

#[test]
fn changing_ratio_and_local_axes_preserves_three_port_power_balance() {
    let mut rows = include_str!("shaft-gearbox.csv").lines();
    for angled in [false, true] {
        let (mut links, mut world, mut train) = scene(angled);
        for n in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 34);
            assert_eq!(row[..2], [f64::from(angled), n as f64]);
            if let Some(ratio) = match n {
                9 => Some(-0.75),
                25 => Some(1.),
                41 => Some(0.2),
                49 => Some(1.25),
                _ => None,
            } {
                assert!(links.set_gearbox_ratio(0, ratio, &world, &train));
            }
            if let Some(axis) = match n {
                17 => Some(Vec3::new(2., 3., -6.)),
                33 => Some(Vec3::new(-2., 1., 2.)),
                57 => Some(Vec3::X),
                _ => None,
            } {
                assert!(links.set_gearbox_axis(0, axis, angled && n == 33, &world, &train));
            }
            train.shafts[0].torque = row[3];
            train.shafts[1].torque = row[4];
            if matches!(n, 9 | 17 | 33 | 57) {
                let bytes = links.checkpoint(&world, &train).unwrap();
                (links, world, train) = Couplings::restore(&bytes).unwrap();
                assert_eq!(bytes, links.checkpoint(&world, &train).unwrap());
            }
            let before = links.gearbox_state(0, &world, &train).unwrap();
            links.step(&mut world, &mut train, DT).unwrap();
            let s = links.gearbox_state(0, &world, &train).unwrap();
            assert_eq!((s.a, s.b, s.body), (0, 1, 0));
            let p = s.power.unwrap();
            close(p.input, p.output + p.housing);
            close(s.residual, 0.);
            let (ta, tb, t) = links.gearbox_reactions(0).unwrap();
            let truss = world.body(s.body).unwrap();
            let q = truss.orientation;
            let w = truss.angular_velocity;
            let axis = s.axis;
            assert_eq!(s.output_axis.is_some(), angled);
            let out = s.output_axis.unwrap_or(Vec3::ZERO);
            let actual = [
                world.time(),
                train.shafts[0].torque,
                train.shafts[1].torque,
                s.ratio,
                axis.x,
                axis.y,
                axis.z,
                out.x,
                out.y,
                out.z,
                train.shafts[0].angle,
                s.speeds[0],
                train.shafts[1].angle,
                s.speeds[1],
                q.w,
                q.x,
                q.y,
                q.z,
                w.x,
                w.y,
                w.z,
                s.spin.x,
                s.spin.y,
                s.spin.z,
                ta,
                tb,
                t.x,
                t.y,
                t.z,
                p.input,
                p.output,
                p.housing,
            ];
            for (value, expected) in actual.into_iter().zip(&row[2..]) {
                close(value, *expected);
            }
            // Independent local-frame momentum update including gyroscopic torque.
            let momentum = |v: Vec3| Vec3::new(v.x * INERTIA.x, v.y * INERTIA.y, v.z * INERTIA.z);
            let h = momentum(before.spin);
            close(
                (momentum(s.spin) - h - (TORQUE + t - before.spin.cross(h)) * DT).norm(),
                0.,
            );
            for (i, reaction) in [ta, tb].into_iter().enumerate() {
                let rotor = &train.shafts[i];
                close(
                    (rotor.speed - before.speeds[i]) * rotor.inertia,
                    (rotor.torque + reaction) * DT,
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn rejected_edits_preserve_parameters_and_previous_reactions() {
    let (mut links, mut world, mut train) = scene(false);
    links.step(&mut world, &mut train, DT).unwrap();
    let before = links.clone();
    for ratio in [0., f64::INFINITY, f64::NAN, f64::MAX] {
        assert!(!links.set_gearbox_ratio(0, ratio, &world, &train));
    }
    assert!(!links.set_gearbox_ratio(1, 2., &world, &train));
    assert!(!links.set_gearbox_axis(0, Vec3::ZERO, false, &world, &train));
    assert!(!links.set_gearbox_axis(0, Vec3::Z, true, &world, &train));
    assert!(!links.set_gearbox_axis(0, Vec3::X * f64::NAN, false, &world, &train));
    assert_eq!(links, before);
    train.shafts[0].fixed = true;
    train.shafts[1].fixed = true;
    // 1:1 coaxial would eliminate the housing term, leaving no mobile DOFs.
    assert!(!links.set_gearbox_ratio(0, 1., &world, &train));
    assert_eq!(links, before);
}
