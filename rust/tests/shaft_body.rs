//! ChShaftBodyRotation and ChShaftBodyTranslation on the same truss.
//! Regenerate shaft-body.csv with src/tests/rust/shaft-body.sh.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::{checkpoint::Train, Shaft},
};
const DT: f64 = 1. / 128.;
const TORQUE: Vec3 = Vec3::new(0.5, -0.25, 1.);
fn scene() -> (Couplings, System, Train) {
    let mut world = System::new(-Vec3::Z);
    // Use all sweeps to compare both reactions against the SparseQR trace.
    world.joint_solver = chrono_rs::joints::Solver::ChronoPsor;
    let mut truss = Body::new(3., Vec3::new(1., -0.5, 2.)).unwrap();
    truss.inertia = Vec3::new(2., 3., 4.);
    truss.orientation = Quat::new(0.8, 0., 0.6, 0.);
    truss.velocity = Vec3::new(0.5, 0.25, -0.5);
    truss.angular_velocity = Vec3::new(0.25, -0.125, 0.5);
    let slot = truss.add_accumulator().unwrap();
    assert!(truss.accumulate_torque(slot, TORQUE, true));
    world.add_body(truss);
    let shaft = |inertia, angle, speed| Shaft {
        inertia,
        angle,
        speed,
        ..Shaft::default()
    };
    let train = Train {
        shafts: vec![shaft(2., 8., 0.25), shaft(0.5, -4., -0.125)],
        ..Train::default()
    };
    let mut links = Couplings::default();
    for link in [
        Coupling::Rotation {
            shaft: 0,
            body: 0,
            axis: Vec3::X * 2.,
        },
        Coupling::Translation {
            shaft: 1,
            body: 0,
            axis: Vec3::Y * (-3.),
            point: Vec3::new(0., 0.25, 0.5),
        },
    ] {
        let i = links.add(link, &world, &train).unwrap();
        assert_eq!(
            links
                .shaft_body_state(i, &world, &train)
                .unwrap()
                .chrono_reaction,
            None
        );
    }
    (links, world, train)
}
fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}
fn close(x: f64, y: f64) {
    assert!((x - y).abs() < 1e-10, "{x} vs {y}");
}
#[test]
fn moving_anchor_matches_chrono_and_balances_impulses() {
    let (mut c, mut w, mut t) = scene();
    let mut rows = include_str!("shaft-body.csv").lines();
    let mut drift: f64 = 0.;
    for n in 1..=96 {
        assert!(match n {
            17 => c.set_shaft_direction(0, Vec3::new(2., 3., -6.), &w, &t),
            25 => c.set_shaft_direction(1, Vec3::new(-2., 1., 2.), &w, &t),
            33 => c.set_shaft_point(1, Vec3::new(-0.25, 0.5, -0.75), &w, &t),
            49 =>
                c.set_shaft_direction(0, Vec3::Z * (-4.), &w, &t)
                    && c.set_shaft_direction(1, Vec3::Z * 2., &w, &t)
                    && c.set_shaft_point(1, Vec3::ZERO, &w, &t),
            65 => c.set_shaft_point(1, Vec3::new(0.75, 0., 0.25), &w, &t),
            81 => c.set_shaft_direction(0, Vec3::X, &w, &t),
            _ => true,
        });
        t.shafts[0].torque = if n <= 48 { 4. } else { -2. };
        t.shafts[1].torque = if n <= 48 { -1. } else { 3. };
        let bytes = c.checkpoint(&w, &t).unwrap();
        (c, w, t) = Couplings::restore(&bytes).unwrap();
        assert_eq!(bytes, c.checkpoint(&w, &t).unwrap());
        let old = w.body(0).unwrap().clone();
        let omega = old.direction_to_local(old.angular_velocity);
        let speeds = [t.shafts[0].speed, t.shafts[1].speed];
        c.step(&mut w, &mut t, DT).unwrap();
        let [r, s] = [0, 1].map(|i| c.shaft_body_state(i, &w, &t).unwrap());
        let [a, b] = [r, s].map(|v| v.chrono_reaction.unwrap());
        assert_eq!((r.shaft, r.body, s.shaft, s.body), (0, 0, 1, 0));
        assert_eq!(r.point, None);
        let p = s.point.unwrap();
        let body = w.body(0).unwrap();
        let q = body.orientation;
        let spin = body.direction_to_local(body.angular_velocity);
        let projected =
            old.direction_to_world(s.axis).dot(body.velocity) + p.cross(s.axis).dot(spin);
        close(r.residual, 0.);
        close(s.shaft_speed, projected);
        close(s.residual, s.shaft_speed - s.body_speed);
        drift = drift.max(s.residual.abs());
        let mut values = vec![n as f64, w.time(), t.shafts[0].torque, t.shafts[1].torque];
        for v in [r.axis, s.axis, p] {
            values.extend(xyz(v));
        }
        values.extend([
            t.shafts[0].angle,
            r.shaft_speed,
            t.shafts[1].angle,
            s.shaft_speed,
        ]);
        values.extend(xyz(body.position));
        values.extend(xyz(body.velocity));
        values.extend([q.w, q.x, q.y, q.z]);
        values.extend(xyz(body.angular_velocity));
        values.extend(xyz(spin));
        for (i, reaction) in [a, b].into_iter().enumerate() {
            values.push(reaction.shaft);
            values.extend(xyz(reaction.body));
            let shaft = t.shafts[i];
            close(c.reactions[i], -reaction.shaft);
            close(
                (shaft.speed - speeds[i]) * shaft.inertia,
                (shaft.torque - reaction.shaft) * DT,
            );
        }
        values.extend([r.body_speed, s.body_speed, projected]);
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        assert_eq!(values.len(), row.len());
        for (x, y) in values.into_iter().zip(row) {
            close(x, y);
        }
        // Chrono getters have the opposite sign to the loads in the equations.
        let force = old.direction_to_world(-b.body) - Vec3::Z * 3.;
        close(
            ((body.velocity - old.velocity) * 3. - force * DT).norm(),
            0.,
        );
        let momentum = |v: Vec3| Vec3::new(2. * v.x, 3. * v.y, 4. * v.z);
        let torque = TORQUE - a.body - p.cross(b.body) - omega.cross(momentum(omega));
        close((momentum(spin) - momentum(omega) - torque * DT).norm(), 0.);
    }
    assert!(rows.next().is_none() && drift > 0.002);
}
#[test]
fn rejected_attachment_edits_leave_snapshots_unchanged() {
    let (mut c, mut w, mut t) = scene();
    let gear = Coupling::gearbox(0, 1, 0, Vec3::X, None);
    c.add(gear, &w, &t).unwrap();
    c.step(&mut w, &mut t, DT).unwrap();
    let bytes = c.checkpoint(&w, &t).unwrap();
    for axis in [Vec3::ZERO, Vec3::new(f64::NAN, 0., 0.)] {
        assert!(!c.set_shaft_direction(0, axis, &w, &t));
    }
    assert!(!c.set_shaft_point(0, Vec3::X, &w, &t));
    assert!(!c.set_shaft_point(1, Vec3::new(f64::INFINITY, 0., 0.), &w, &t));
    assert!(!c.set_shaft_direction(2, Vec3::Y, &w, &t));
    assert!(!c.set_shaft_point(3, Vec3::X, &w, &t));
    assert_eq!(c.shaft_body_state(2, &w, &t), None);
    assert_eq!(bytes, c.checkpoint(&w, &t).unwrap());
}
