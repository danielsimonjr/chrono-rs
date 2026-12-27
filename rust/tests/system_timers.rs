//! The timers and the real-time factor of ChSystem against the facts of system-timers.csv, and a step that stops at each
//! reading of its clock against the plain step, bit for bit.
use chrono_rs::{
    joints::{Joint, Mode, Solver},
    math::Vec3,
    physics::{Body, Nsc, StepTimers, System},
    timestepper::Type,
};
use std::cell::Cell;

const H: f64 = 1. / 128.;

/// A clock that goes on by 1 ms from one reading to the next.
fn ticks() -> u64 {
    thread_local!(static N: Cell<u64> = const { Cell::new(0) });
    N.set(N.get() + 1);
    N.get() * 1_000_000
}

fn list(t: StepTimers) -> [f64; 8] {
    [
        t.step,
        t.advance,
        t.ls_solve,
        t.ls_setup,
        t.jacobian,
        t.collision,
        t.setup,
        t.update,
    ]
}

fn scene(id: usize) -> System {
    let mut world = System::new(Vec3::new(0., 0., -10.));
    if id != 1 {
        assert!(world.set_nsc(Some(Nsc::default())));
    }
    let ball = |x| {
        let mut ball = Body::new(2., Vec3::new(x, 0., 0.4)).unwrap();
        ball.radius = 0.5;
        ball
    };
    let contact = [0, 1, 4].contains(&id);
    let make = |x| {
        if contact {
            ball(x)
        } else {
            Body::new(2., Vec3::new(x, 0., 0.4)).unwrap()
        }
    };
    let a = world.add_body(make(0.));
    if id == 4 {
        let b = world.add_body(make(3.));
        world.joints.push(Joint::Distance {
            a,
            b,
            length: 3.,
            mode: Mode::Rod,
        });
    }
    if contact {
        let mut floor =
            Body::cuboid(1000., Vec3::new(0., 0., -0.5), Vec3::new(20., 20., 1.)).unwrap();
        floor.fixed = true;
        world.add_body(floor);
        world.joint_solver = Solver::ChronoPsor;
    }
    if id == 3 {
        world.set_timestepper_type(Type::Hht).unwrap();
    }
    world
}

#[test]
fn timers_and_factor_match_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("system-timers.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 25);
    for (id, stages) in rows.chunks(5).enumerate() {
        let mut world = scene(id);
        world.set_clock(Some(ticks));
        for (stage, row) in stages.iter().enumerate() {
            assert_eq!(row[..2], [id as f64, stage as f64]);
            match stage {
                1 => {
                    world.step(H).unwrap();
                    world.step(H).unwrap();
                }
                2 => world.reset_timers(),
                3 => assert!(world.set_rtf(2.5)),
                4 => world.step(H).unwrap(),
                _ => {}
            }
            let what = format!("scene {id} stage {stage}");
            let t = list(world.step_timers());
            for (i, (&t, &positive)) in t.iter().zip(&row[2..10]).enumerate() {
                if id == 3 && i > 1 {
                    // The parts of an implicit step have no timers of their own.
                    assert_eq!(t, 0., "{what}");
                } else if i == 7 {
                    // This port always applies the loads before the solve.
                    assert!(positive == 0. || t > 0., "{what}");
                } else {
                    assert_eq!(f64::from(t > 0.), positive, "{what} timer {i}");
                }
            }
            assert!(row[10] == 1. && t[0] >= t[1] + t[5] + t[6] - 1e-15);
            assert!(row[11] == 1. && t[1] >= t[2] + t[3] + t[4] - 1e-15);
            assert_eq!(f64::from(world.rtf() == t[0] / H), row[12], "{what}");
            if stage == 0 || stage == 3 {
                assert_eq!(world.rtf(), row[13]);
            }
            assert_eq!(world.time(), row[14]);
        }
        // Without a clock the timers are 0, whatever the step before left.
        world.set_clock(None);
        world.step(H).unwrap();
        assert_eq!(list(world.step_timers()), [0.; 8], "scene {id}");
    }
}

/// The states of the bodies and the contacts, without the identifiers that each body takes.
fn motion(world: &System) -> String {
    let state = |b: &Body| {
        let rates = (b.velocity, b.angular_velocity, b.acceleration);
        (b.position, b.orientation, rates, b.angular_acceleration)
    };
    let states: Vec<_> = world.bodies().iter().map(state).collect();
    format!("{states:?}{:?}", world.contact_reports())
}

#[test]
fn a_stopped_step_is_the_plain_step() {
    for id in 0..5 {
        let mut plain = scene(id);
        let mut stopped = scene(id);
        let mut parts = 0;
        for k in 0..4 {
            plain.step(H).unwrap();
            let mut step = stopped.timed_step(H);
            let mut now = 0;
            let (world, end) = loop {
                now += 1_000_000;
                if let Some(end) = step.resume(now) {
                    break end;
                }
            };
            end.unwrap().unwrap();
            parts = now / 1_000_000 - 1;
            stopped = world;
            assert_eq!(motion(&plain), motion(&stopped), "scene {id} step {k}");
            // Each part took one tick, and the sum is the step.
            let t = stopped.step_timers();
            assert!((t.step - parts as f64 * 1e-3).abs() < 1e-15);
            assert_eq!(stopped.rtf(), t.step / H);
            // Without a clock there are no times.
            assert_eq!(list(plain.step_timers()), [0.; 8]);
        }
        assert_eq!(parts, if id == 3 { 1 } else { 7 }, "scene {id}");
        // Ended at any of its readings, the step leaves the system as it was, its hooks included.
        let before = format!("{:?}{:?}", stopped.bodies(), stopped.step_timers());
        for readings in 0..=parts {
            let mut step = stopped.timed_step(H);
            for now in 0..readings {
                assert!(step.resume(now).is_none());
            }
            stopped = step.cancel().unwrap();
            assert_eq!(
                before,
                format!("{:?}{:?}", stopped.bodies(), stopped.step_timers())
            );
            assert_eq!(stopped.time(), plain.time());
        }
        plain.step(H).unwrap();
        stopped.step(H).unwrap();
        assert_eq!(motion(&plain), motion(&stopped));
    }
}

#[test]
fn a_refused_step_and_factor_change_nothing() {
    let mut world = scene(0);
    world.set_clock(Some(ticks));
    world.step(H).unwrap();
    let before = (list(world.step_timers()), world.rtf());
    assert!(world.step(-1.).is_err());
    for factor in [-1., f64::NAN, f64::INFINITY] {
        assert!(!world.set_rtf(factor));
    }
    assert_eq!((list(world.step_timers()), world.rtf()), before);
    let mut step = world.timed_step(f64::NAN);
    // The step fails before its second reading.
    let (world, end) = step.resume(0).unwrap();
    assert!(matches!(end, Some(Err(_))));
    assert_eq!((list(world.step_timers()), world.rtf()), before);
    // A copy starts without times, as ChSystem copies none.
    let mut copy = world.empty_copy().unwrap();
    assert_eq!((list(copy.step_timers()), copy.rtf()), ([0.; 8], 0.));
    // It keeps the clock.
    copy.step(H).unwrap();
    assert!(copy.step_timers().step > 0.);
    // ChSystem::Clear keeps the timers and the factor.
    let mut world = world;
    world.clear();
    assert_eq!((list(world.step_timers()), world.rtf()), before);
    world.step(H).unwrap();
    assert!(world.step_timers().step > 0.);
}
