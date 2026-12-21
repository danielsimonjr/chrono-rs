//! Replays warm VI solves of shaft-coupled-sweep.sh.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::{checkpoint::Train, Link, Shaft},
    solver::{ChronoPsor, PJacobi},
};
const TORQUE: Vec3 = Vec3::new(0.5, -0.25, 1.);
fn scene(jacobi: bool, angled: bool) -> (Couplings, System, Train) {
    let mut world = System::new(-Vec3::Z);
    if jacobi {
        world.joint_solver = Solver::PJacobi;
        assert!(world.set_jacobi_settings(PJacobi {
            max_iterations: 6,
            omega: 0.25,
            sharpness: 0.875,
            ..Default::default()
        }));
    } else {
        world.joint_solver = Solver::ChronoPsor;
        assert!(world.set_chrono_psor_settings(ChronoPsor {
            max_iterations: 6,
            omega: 0.75,
            sharpness: 0.875,
            ..Default::default()
        }));
    }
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
        shafts: vec![
            shaft(2., 8., 0.25),
            shaft(0.5, -4., -0.125),
            shaft(0.75, 0., 0.),
        ],
        links: vec![Link::Clutch {
            a: 0,
            b: 1,
            capacity: 2.5,
            modulation: 0.25,
        }],
        ..Train::default()
    };
    let mut links = Couplings::default();
    for link in [
        Coupling::Gearbox {
            a: 0,
            b: 1,
            body: 0,
            ratio: -0.75,
            axis: Vec3::Z,
            output_axis: angled.then_some(Vec3::X),
        },
        Coupling::Rotation {
            shaft: 1,
            body: 0,
            axis: Vec3::X,
        },
        Coupling::Translation {
            shaft: 2,
            body: 0,
            axis: -Vec3::Y,
            point: Vec3::new(0., 0.25, 0.5),
        },
    ] {
        links.add(link, &world, &train).unwrap();
    }
    (links, world, train)
}
fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn moving_housing_warm_reactions_survive_change_of_ratio_and_timestep() {
    let mut rows = include_str!("shaft-coupled-sweep.csv").lines();
    for jacobi in [false, true] {
        for angled in [false, true] {
            let (mut c, mut w, mut t) = scene(jacobi, angled);
            for n in 1..=32 {
                let data = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse::<f64>().unwrap())
                    .collect::<Vec<_>>();
                assert_eq!(data.len(), 45);
                assert_eq!(
                    &data[..3],
                    &[f64::from(jacobi), f64::from(angled), n as f64]
                );
                let dt = data[3];
                assert!(c.set_gearbox_ratio(0, data[4], &w, &t));
                assert!(t.set_modulation(0, data[5]));
                for (s, load) in t.shafts.iter_mut().zip(&data[6..9]) {
                    s.torque = *load;
                }
                if n == 25 {
                    if jacobi {
                        assert!(w.set_jacobi_settings(PJacobi {
                            tolerance: 0.005,
                            ..w.jacobi_settings()
                        }));
                    } else {
                        assert!(w.set_chrono_psor_settings(ChronoPsor {
                            tolerance: 0.005,
                            ..w.chrono_psor_settings()
                        }));
                    }
                }
                if n == 17 || n == 25 {
                    let bytes = c.checkpoint(&w, &t).unwrap();
                    (c, w, t) = Couplings::restore(&bytes).unwrap();
                    assert_eq!(bytes, c.checkpoint(&w, &t).unwrap());
                }
                c.step_warm(&mut w, &mut t, dt).unwrap();
                let b = w.body(0).unwrap();
                let q = b.orientation;
                let mut got = vec![];
                for s in &t.shafts {
                    got.extend([s.angle, s.speed]);
                }
                got.extend(xyz(b.position));
                got.extend(xyz(b.velocity));
                got.extend([q.w, q.x, q.y, q.z]);
                got.extend(xyz(b.angular_velocity));
                let (a, out, housing) = c.gearbox_reactions(0).unwrap();
                got.extend([t.reactions[0], a, out]);
                got.extend(xyz(housing));
                for index in [1, 2] {
                    let reaction = c
                        .shaft_body_state(index, &w, &t)
                        .unwrap()
                        .chrono_reaction
                        .unwrap();
                    got.push(reaction.shaft);
                    got.extend(xyz(reaction.body));
                }
                let stats = if jacobi {
                    w.jacobi_solve_stats()
                } else {
                    w.chrono_psor_solve_stats()
                }
                .unwrap();
                got.extend([
                    stats.iterations as f64,
                    stats.max_violation,
                    stats.max_delta,
                ]);
                assert_eq!(got.len(), 36);
                for (i, (value, expected)) in got.into_iter().zip(&data[9..]).enumerate() {
                    assert!(
                        (value - expected).abs() < 1e-10,
                        "jacobi {jacobi} angled {angled} step {n} col {}: {value} vs {expected}",
                        i + 9
                    );
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn unsupported_solver_and_invalid_dt_leave_warm_reactions_unchanged() {
    let (mut c, mut w, mut t) = scene(false, false);
    c.step_warm(&mut w, &mut t, 1. / 128.).unwrap();
    let before = c.checkpoint(&w, &t).unwrap();
    assert!(c.step_warm(&mut w, &mut t, 0.).is_err());
    assert_eq!(before, c.checkpoint(&w, &t).unwrap());
    // A finite saved force can overflow when converted to an impulse.
    // Reject the warm solve after trial integration without committing either state.
    c.reactions[2] = f64::MAX;
    let before = c.checkpoint(&w, &t).unwrap();
    assert!(c.step_warm(&mut w, &mut t, 2.).is_err());
    assert_eq!(before, c.checkpoint(&w, &t).unwrap());
    c.reactions[2] = 0.;
    w.joint_solver = Solver::Psor;
    let before = c.checkpoint(&w, &t).unwrap();
    assert!(c.step_warm(&mut w, &mut t, 1. / 128.).is_err());
    assert_eq!(before, c.checkpoint(&w, &t).unwrap());
}
