// The relocation and steering windows of wheeled-windows.cpp. See wheeled-windows.md.
use super::*;

fn table(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

struct Maxima {
    name: String,
    bounds: Vec<f64>,
    peak: [f64; 22],
    at: [i32; 22],
}

impl Maxima {
    fn new(name: String) -> Self {
        let bounds: Vec<_> = include_str!("wheeled-windows.tsv")
            .lines()
            .find_map(|line| {
                let mut fields = line.split_ascii_whitespace();
                (fields.next() == Some(&name)).then(|| fields.map(|f| f.parse().unwrap()).collect())
            })
            .unwrap();
        assert_eq!(bounds.len(), 22);
        Self {
            name,
            bounds,
            peak: [0.; 22],
            at: [0; 22],
        }
    }

    fn sample(&mut self, row: &[f64], expected: &[f64]) {
        assert!((row[1] - expected[1]).abs() <= 1e-13);
        for (i, &limit) in self.bounds.iter().enumerate() {
            let e = (row[i + 2] - expected[i + 2]).abs();
            assert!(
                e <= limit,
                "{} step {} column {} error {e} exceeds {limit}",
                self.name,
                row[0],
                i + 2
            );
            if e > self.peak[i] {
                (self.peak[i], self.at[i]) = (e, row[0] as i32);
            }
        }
    }
}

fn snapshot(s: &Scene, step: i32, t: f64, shift: Option<usize>) -> Vec<f64> {
    let mut v = row(s, step.unsigned_abs() as usize, shift);
    v[0] = f64::from(step);
    v[1] = t;
    let a = s.world.bodies()[s.car.car.chassis.body].velocity;
    v.extend([a.x, a.y, a.z]);
    v
}

fn check_move(before: &[f64], after: &[f64]) {
    let q = |v: &[f64]| Quat::new(v[5], v[6], v[7], v[8]);
    let local = |v: &[f64]| q(v).conjugate().rotate(Vec3::new(v[21], v[22], v[23]));
    assert!((after[2] - 10.).abs() <= 1e-12 && (after[3] + 5.).abs() <= 1e-12);
    assert!((q(after).cardan_zyx().unwrap().z - 1.).abs() < 1e-12);
    for i in [4, 9, 10, 11, 12, 13] {
        assert!((before[i] - after[i]).abs() <= 1e-9);
    }
    assert!((local(before) - local(after)).norm() <= 1e-9);
}

// Only the phase-2 force acts on the vehicle. Phase 1 still uses the pre-move contact frame.
fn check_loads(s: &Scene, loads: &[Vec<f64>]) {
    let frame = s.car.ref_frame(&s.world).unwrap().frame;
    let read = |row: &[f64], i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
    for (w, &id) in s.car.car.wheels.iter().enumerate() {
        let wheel = s.world.wheel_state(id).unwrap();
        let (p, f, m) = (wheel.position, wheel.force, wheel.moment);
        let inv = frame.rotation.conjugate();
        let real = [
            p,
            f,
            m,
            frame.inverse_transform_point(p),
            inv.rotate(f),
            inv.rotate(m),
        ];
        let expected = &loads[8 + w];
        assert_eq!(expected[1..3], [2., w as f64]);
        assert!((f - read(&loads[4 + w], 6)).norm() > 10., "stale force");
        for (i, &v) in real.iter().enumerate() {
            let e = (v - read(expected, 3 + 3 * i)).norm();
            assert!(
                e <= if i % 3 == 0 { 1e-11 } else { 1e-8 },
                "wheel {w} vector {i} error {e}"
            );
        }
    }
}

// Infinity norms for the steering link and arm in the compiled body order,
// then the largest shaft-speed difference. Signed quaternion components are
// equivalent up to reversal of all four signs.
fn steering_error(s: &Scene, map: &[usize], state: &State) -> [f64; 9] {
    let (bodies, shafts, _) = capture(s, map);
    let mut e = [0.; 9];
    let max = |a: &[f64], b: &[f64], sign: f64| {
        a.iter()
            .zip(b)
            .map(|(x, y)| (x - sign * y).abs())
            .fold(0., f64::max)
    };
    for (index, body) in [(1, 0), (2, 4)] {
        let a = bodies[index];
        let b = state.bodies[index];
        e[body] = max(&a[..3], &b[..3], 1.);
        e[body + 1] = max(&a[3..7], &b[3..7], 1.).min(max(&a[3..7], &b[3..7], -1.));
        e[body + 2] = max(&a[7..10], &b[7..10], 1.);
        e[body + 3] = max(&a[10..], &b[10..], 1.);
    }
    e[8] = shafts
        .iter()
        .zip(&state.shafts)
        .map(|(a, b)| (a[1] - b[1]).abs())
        .fold(0., f64::max);
    assert!(e.iter().all(|v| v.is_finite()));
    e
}

// The matched steering runs change only the sweep budget after step 1640.
// Check that the high-budget reference is a valid control before using it.
struct SteeringControl {
    data: Vec<Vec<f64>>,
    impulses: Vec<f64>,
}

fn steering_control(history: &str, trace: &[Vec<f64>]) -> SteeringControl {
    let high = table(include_str!("../steering-16384.csv"));
    let high_trace = table(include_str!("../steering-16384-reactions.csv"));
    let start = (STEERING_WINDOW * ROW_STEPS) as f64;
    let prefix = |text: &str| {
        let rows = table(text);
        rows.iter().find(|r| r[1] == start).unwrap()[1..].to_vec()
    };
    assert_eq!(
        prefix(history),
        prefix(include_str!("../steering-16384-state.csv"))
    );
    let bounds = Maxima::new("steering-16384-restart".into()).bounds;
    for (limit, ordinary) in bounds.iter().zip(&CONVERGED[2..]) {
        assert_eq!(*limit, ordinary.unwrap_or(0.));
    }
    assert_eq!(trace.len(), 5);
    assert_eq!(high_trace.len(), trace.len());
    for (normal, control) in trace.iter().zip(&high_trace) {
        assert_eq!(normal[1..5], control[1..5]); // step, clock, setpoint, rate
        assert_eq!(normal[5], 4096.);
        assert_eq!(control[5], 16384.);
        assert!(control[6] >= 0. && control[6] < normal[6]);
    }
    SteeringControl {
        data: high,
        impulses: high_trace.iter().map(|r| -0.5 * r[12]).collect(),
    }
}

struct Case {
    name: &'static str,
    sweeps: usize,
    data: &'static str,
    history: &'static str,
    trace: &'static str,
    loads: &'static str,
}

impl Case {
    fn run(&self) {
        let sweeps = self.sweeps;
        let relocate = !self.loads.is_empty();
        let initial = self.trace.is_empty();
        let data = table(self.data);
        let trace = table(self.trace);
        let loads = table(self.loads);
        let (masses, _, states) = states_of(self.history, sweeps as f64);
        assert_eq!(
            data.len(),
            if relocate {
                82
            } else if initial {
                2
            } else {
                8
            }
        );
        assert_eq!(states.len(), data.len());
        let locate = |i: i32| data.iter().position(|r| r[1] == f64::from(i)).unwrap();
        let expected = |i: i32| &data[locate(i)][1..];
        for (r, s) in data.iter().zip(&states) {
            assert_eq!(r[2], s.time);
            assert_eq!(
                r[25],
                if !relocate && r[1] == 0. {
                    4096.
                } else {
                    sweeps as f64
                }
            );
            assert!(r[26] <= r[25] && r[27] >= 0.);
        }
        if relocate {
            check_move(expected(800), expected(-1));
        }
        let control =
            (self.name == "steering-4096").then(|| steering_control(self.history, &trace));
        let base = lagged_scene_with(sweeps);
        let map = body_map(&base, &masses, &states[0]);
        let jump = if relocate { 300 } else { 1650 };
        let replay = |kind: &str, windows: Vec<(usize, usize)>| {
            let mut result = Maxima::new(format!("{}-{kind}", self.name));
            for (start, end) in windows {
                let state = &states[locate(start as i32)];
                let mut s = copy(&base);
                // Step zero is an installation. restart_from primes the torque
                // history of a completed step, which the first throttle must lack.
                if !(relocate && start == 0) {
                    s.car
                        .restart_from(&mut s.world, &mut s.train, &vehicle_state(&map, state))
                        .unwrap();
                }
                let mut t = state.time;
                let prior = expected(start as i32)[20];
                let mut shift = (prior >= 0.).then_some(prior as usize);
                let mut moves = 0;
                for i in start..end {
                    if relocate && i == 800 {
                        let before = snapshot(&s, 800, t, shift);
                        s.car.relocate(&mut s.world, [10., -5.], 1.).unwrap();
                        let after = snapshot(&s, -1, t, shift);
                        check_move(&before, &after);
                        result.sample(&after, expected(-1));
                        moves += 1;
                    }
                    let input = if relocate {
                        let mut d = DriverCommands::default();
                        assert!(d.set_throttle(0.5));
                        assert!(d.set_steering(if t >= 0.3 { 0.3 } else { 0. }));
                        d
                    } else {
                        inputs(t)
                    };
                    if initial || kind == "jump" {
                        assert!(steering_error(&s, &map, state)
                            .into_iter()
                            .all(|v| v <= 1e-11));
                    }
                    s.car
                        .synchronize(&mut s.world, &mut s.train, &input)
                        .unwrap();
                    if relocate && i == 800 && start == 800 {
                        check_loads(&s, &loads);
                    }
                    // Also check all five commands on the uninterrupted restart.
                    if kind == "jump" || (control.is_some() && (jump..jump + 5).contains(&i)) {
                        let r = &trace[i - jump];
                        assert_eq!(r.len(), 122);
                        let Joint::Drive(drive) = &s.world.joints[s.car.car.steering.actuator()]
                        else {
                            panic!()
                        };
                        let set = drive.setpoint().unwrap();
                        assert_eq!(r[..3], [sweeps as f64, i as f64, t]);
                        assert!(
                            (set.value + r[3]).abs() <= 2e-15 && (set.rate + r[4]).abs() <= 2e-12
                        );
                    }
                    let gear = s.car.gear(&s.train);
                    let refresh = relocate && i == 800;
                    if refresh {
                        if kind == "event" && start == 800 && sweeps == 4096 {
                            let mut stale = copy(&s);
                            stale
                                .car
                                .advance(
                                    &mut stale.world,
                                    &mut stale.train,
                                    &mut stale.links,
                                    TIME_STEP,
                                )
                                .unwrap();
                            let error = (row(&stale, 801, shift)[15] - expected(801)[15]).abs();
                            assert!(error > 2e-4, "stale engine speed error {error}");
                        }
                        // ForceUpdate refreshes the engine and converter too.
                        s.car.set_powertrain_lag(false);
                    }
                    s.car
                        .advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
                        .unwrap();
                    if refresh {
                        s.car.set_powertrain_lag(true);
                    }
                    t += TIME_STEP;
                    if s.car.gear(&s.train) != gear {
                        shift = Some(i);
                    }
                    let step = (i + 1) as i32;
                    if let Some(high) = control.as_ref().filter(|_| kind == "restart") {
                        if (jump..jump + high.impulses.len()).contains(&i) {
                            // The two C++ budgets disagree even with the same starting state.
                            // Account for that spread only on this cross-budget comparison.
                            let target = high.impulses[i - jump];
                            let spread = (-0.5 * trace[i - jump][12] - target).abs();
                            let actual = TIME_STEP
                                * s.world
                                    .drive_reaction(s.car.car.steering.actuator())
                                    .unwrap();
                            assert_eq!(s.world.contact_solve_stats().unwrap().iterations, sweeps);
                            assert!((actual - target).abs() <= spread + 2e-3 + 1e-3 * target.abs(),
                                "input {i} steering impulse {actual} vs {target}, C++ spread {spread}");
                            eprintln!("input {i} steering impulse {actual} vs {target}, C++ spread {spread}");
                        }
                        if matches!(step, 1650 | 1651) {
                            let compiled =
                                high.data.iter().find(|r| r[1] == f64::from(step)).unwrap();
                            assert_eq!(compiled[26], 16384.);
                            let mut before = Maxima::new("steering-16384-restart".into());
                            before.sample(&snapshot(&s, step, t, shift), &compiled[1..]);
                            eprintln!(
                                "steering 4096 vs 16384 before command at {step}: {:?}",
                                before.peak
                            );
                        }
                    }
                    if i + 1 == end
                        || (kind == "free" && data.iter().any(|r| r[1] == f64::from(step)))
                        || (kind == "event" && i == 799)
                    {
                        result.sample(&snapshot(&s, step, t, shift), expected(step));
                    }
                    if initial {
                        let e = steering_error(&s, &map, &states[locate(step)]);
                        eprintln!("{} step {step} steering {e:?}", self.name);
                    }
                    if kind == "jump" {
                        let stats = s.world.contact_solve_stats().unwrap();
                        assert_eq!(stats.iterations, sweeps);
                        let e = steering_error(&s, &map, &states[locate(step)]);
                        // The compiled angle row uses a half-angle and the opposite sign.
                        // Compare the impulse of that row, not the whole joint torque.
                        let motor = s
                            .world
                            .drive_reaction(s.car.car.steering.actuator())
                            .unwrap();
                        let reference = -0.5 * trace[i - jump][12];
                        let impulse = TIME_STEP * motor;
                        if sweeps >= 4096 {
                            assert!((impulse - reference).abs() <= 2e-3 + 1e-3 * reference.abs());
                        }
                        eprintln!("{} step {step} {stats:?}, steering {e:?} impulse {impulse} reference {reference}", self.name);
                    }
                }
                assert_eq!(moves, usize::from(relocate && start <= 800 && end > 800));
            }
            eprintln!("{} {:?} at {:?}", result.name, result.peak, result.at);
        };
        if initial {
            replay("initial", vec![(0, 1)]);
            return;
        }
        replay("jump", (jump..jump + 4).map(|i| (i, i + 1)).collect());
        replay(
            "restart",
            if relocate {
                (0..75).map(|i| (i * 20, i * 20 + 20)).collect()
            } else {
                vec![(1640, 1660)]
            },
        );
        if relocate {
            replay("event", vec![(780, 820), (800, 801)]);
            if sweeps == 150 {
                replay("free", vec![(0, 1500)]);
            }
        }
    }
}

macro_rules! run_case {
    ($name:literal,$sweeps:expr,$trace:expr,$loads:expr) => {
        Case {
            name: $name,
            sweeps: $sweeps,
            data: include_str!(concat!("../", $name, ".csv")),
            history: include_str!(concat!("../", $name, "-state.csv")),
            trace: $trace,
            loads: $loads,
        }
        .run()
    };
}

#[test]
fn relocation_at_150_sweeps_smoke_test() {
    run_case!(
        "relocate-150",
        150,
        include_str!("../relocate-150-reactions.csv"),
        include_str!("../relocate-150-forces.csv")
    );
}

#[test]
fn relocation_at_4096_sweeps() {
    run_case!(
        "relocate-4096",
        4096,
        include_str!("../relocate-4096-reactions.csv"),
        include_str!("../relocate-4096-forces.csv")
    );
}

#[test]
fn steering_jump_and_normalized_control() {
    run_case!("steering-raw", 4096, "", "");
    run_case!("steering-normalized", 4096, "", "");
    run_case!(
        "steering-4096",
        4096,
        include_str!("../steering-4096-reactions.csv"),
        ""
    );
}
