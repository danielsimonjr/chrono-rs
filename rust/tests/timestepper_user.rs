//! Replays timestepper-user.sh: the timesteppers, static analyses and assembly analysis on a user-made system.
//!
//! Tolerance 1e-10 relative to the larger of 1 and the largest reference value of a vector; multipliers and accelerations of a
//! step of h seconds carry the rounding error of a division by h²: they get 1e-9, or 4 ε / h² for the small steps that the
//! step size control of the HHT method chooses. The printed text is compared word by word, its
//! numbers within 1e-4 of their size where they are above the rounding errors of the norms they show.
use chrono_rs::constrained_hht::{AssemblyExit, AssemblyLevel, AssemblySettings, JacobianUpdate};
use chrono_rs::linear::LinearError;
use chrono_rs::timestepper::{
    ConstraintPenalty, ExplicitMethod, ImplicitControls, Integrable, Network, NetworkConstraint,
    NetworkLink, NetworkLoad, StaticEvent, StaticKind, StaticSolver, StepError, Timestepper,
    TimestepperKind,
};
use chrono_rs::truss::StaticTolerance;
use std::collections::BTreeMap;

const STATES: f64 = 1e-10;
const FORCES: f64 = 1e-9;

struct Row(std::vec::IntoIter<f64>);
impl Row {
    fn next(&mut self) -> f64 {
        self.0.next().unwrap()
    }
    fn index(&mut self) -> usize {
        self.next() as usize
    }
    fn flag(&mut self) -> bool {
        self.next() != 0.
    }
    fn list(&mut self, n: usize) -> Vec<f64> {
        (0..n).map(|_| self.next()).collect()
    }
    fn end(mut self, what: &str) {
        assert!(self.0.next().is_none(), "{what}");
    }
}

fn rows(kind: f64) -> impl Iterator<Item = Row> {
    include_str!("timestepper-user.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(move |l| l[0] == kind)
        .map(|l| {
            let mut row = Row(l.into_iter());
            row.next();
            row
        })
}

fn sections() -> BTreeMap<&'static str, &'static str> {
    let text = include_str!("timestepper-user.txt");
    text.split("@@ ")
        .skip(1)
        .map(|s| s.split_once('\n').unwrap())
        .collect()
}

#[derive(Clone)]
struct Data {
    masses: Vec<f64>,
    links: Vec<NetworkLink>,
    loads: Vec<NetworkLoad>,
    constraints: Vec<NetworkConstraint>,
    x: Vec<f64>,
    v: Vec<f64>,
}

impl Data {
    fn network(&self) -> Network {
        let mut n = Network::new(
            self.masses.clone(),
            self.links.clone(),
            self.loads.clone(),
            self.constraints.clone(),
        )
        .unwrap();
        n.set_state(&self.x, &self.v, 0.).unwrap();
        n
    }
}

fn systems() -> Vec<Data> {
    rows(0.)
        .map(|mut l| {
            l.next();
            let n = l.index();
            let masses = l.list(n);
            let links = (0..l.index())
                .map(|_| NetworkLink {
                    first: l.index(),
                    second: Some(l.next()).filter(|&j| j >= 0.).map(|j| j as usize),
                    stiffness: l.next(),
                    cubic: l.next(),
                    damping: l.next(),
                })
                .collect();
            let loads = (0..l.index())
                .map(|_| NetworkLoad {
                    coordinate: l.index(),
                    constant: l.next(),
                    amplitude: l.next(),
                    angular_frequency: l.next(),
                })
                .collect();
            let constraints = (0..l.index())
                .map(|_| {
                    let kind = l.index();
                    let terms: Vec<(usize, f64)> =
                        (0..l.index()).map(|_| (l.index(), l.next())).collect();
                    let (a, b) = (l.next(), l.next());
                    match kind {
                        0 => NetworkConstraint::Position {
                            terms,
                            offset: a,
                            rate: b,
                        },
                        1 => NetworkConstraint::Distance {
                            coordinates: terms.iter().map(|t| t.0).collect(),
                            length: a,
                        },
                        _ => NetworkConstraint::Velocity { terms, speed: a },
                    }
                })
                .collect();
            let (x, v) = (l.list(n), l.list(n));
            l.end("system");
            Data {
                masses,
                links,
                loads,
                constraints,
                x,
                v,
            }
        })
        .collect()
}

#[derive(Default)]
struct Worst(usize, f64);
impl Worst {
    fn close(&mut self, got: &[f64], expected: &[f64], tolerance: f64, what: &str) {
        assert_eq!(got.len(), expected.len(), "{what}");
        let size = expected.iter().fold(1_f64, |m, v| m.max(v.abs()));
        for (a, b) in got.iter().zip(expected) {
            let error = (a - b).abs() / size;
            assert!(error <= tolerance, "{what}: {got:?} and {expected:?}");
            self.0 += 1;
            self.1 = self.1.max(error);
        }
    }
}

/// Words are equal. Numbers agree to four digits or are both below the noise of their norm.
fn same_text(got: &str, expected: &str, what: &str) {
    let split = |s: &str| -> Vec<String> {
        s.lines()
            .flat_map(|l| {
                l.split([' ', '=', ',', '(', ')', ';'])
                    .map(str::to_owned)
                    .chain(["\n".into()])
            })
            .collect()
    };
    let (a, b) = (split(got), split(expected));
    let mut label = String::new();
    for (k, (a, b)) in a.iter().zip(&b).enumerate() {
        let context =
            || format!("{what} word {k} after {label}: {a} and {b}\n{got}\n---\n{expected}");
        let number = |s: &str| s.trim_end_matches('.').parse::<f64>().ok();
        if let (Some(x), Some(y)) = (number(a), number(b)) {
            // A weighted correction below 1 has converged. In a step of 1e-4 s it is the rounding error of a division by h²
            // over the absolute tolerance 1e-10. The rate of such corrections is noise.
            let noise = match label.as_str() {
                "rate" => f64::INFINITY,
                "|Ds|" | "|Dl|" | "|Ds|_WRMS" | "|Dl|_WRMS" if x < 1. && y < 1. => 1.,
                "|Ds|" | "|Dl|" | "|Ds|_WRMS" | "|Dl|_WRMS" => 0.1,
                _ => 1e-10,
            };
            assert!((x - y).abs() <= 1e-4 * y.abs() + noise, "{}", context());
        } else {
            assert_eq!(a, b, "{}", context());
        }
        if !a.is_empty() && number(a).is_none() {
            label = a.clone();
        }
    }
    assert_eq!(a.len(), b.len(), "{what}\n{got}\n---\n{expected}");
}

const KINDS: [&str; 14] = [
    "EULER_EXPLICIT_I",
    "EULER_EXPLICIT_II",
    "EULER_SEMI_IMPLICIT",
    "RUNGE_KUTTA",
    "HEUN",
    "LEAPFROG",
    "EULER_IMPLICIT",
    "EULER_IMPLICIT_LINEARIZED",
    "EULER_IMPLICIT_PROJECTED",
    "TRAPEZOIDAL",
    "TRAPEZOIDAL_LINEARIZED",
    "NEWMARK",
    "HHT",
    "CUSTOM",
];

#[test]
fn steps_match_compiled_chrono() {
    let (systems, text) = (systems(), sections());
    let mut worst = Worst::default();
    for mut l in rows(1.) {
        let run = l.index();
        let s = &systems[l.index()];
        let index = l.index();
        let what = format!("run {run} {}", KINDS[index]);
        let kind = match TimestepperKind::parse(KINDS[index]).unwrap() {
            TimestepperKind::ExplicitProjected {
                method,
                stabilization,
                ..
            } => TimestepperKind::ExplicitProjected {
                method,
                stabilization,
                recovery_speed: 0.5,
            },
            kind => kind,
        };
        let mut stepper = Timestepper::new(kind, s.network()).unwrap();
        assert_eq!(stepper.kind().name(), KINDS[index]);
        stepper.set_verbose(true);
        let dt = l.next();
        let updates = [
            JacobianUpdate::EveryIteration,
            JacobianUpdate::EveryStep,
            JacobianUpdate::Never,
            JacobianUpdate::Automatic,
        ];
        let controls = ImplicitControls {
            jacobian_update: updates[l.index()],
            max_iterations: l.index(),
            relative_tolerance: l.next(),
            state_tolerance: l.next(),
            accept_terminated: l.flag(),
            step_control: l.flag(),
            ..Default::default()
        };
        let controls = ImplicitControls {
            multiplier_tolerance: controls.state_tolerance,
            ..controls
        };
        stepper.set_controls(controls).unwrap();
        assert_eq!(*stepper.controls(), controls);
        let penalty = l.next();
        if penalty >= 0. {
            let penalty = ConstraintPenalty {
                stiffness: penalty,
                damping: 0.,
                error: 0.,
            };
            stepper.set_constraints_as_penalty(Some(penalty)).unwrap();
            assert_eq!(stepper.constraints_as_penalty(), Some(penalty));
        }
        stepper
            .set_recovery_speed(Some(l.next()).filter(|&v| v >= 0.))
            .unwrap();
        let (n, m) = (s.masses.len(), s.constraints.len());
        let mut log = String::new();
        let mut ok = true;
        let mut forces = FORCES;
        for step in 0..l.index() {
            if step == 2 {
                stepper.integrable_mut().set_modified(true);
            }
            let before = stepper.integrable().clone();
            let result = stepper.advance(dt);
            log += stepper.log();
            ok = l.flag();
            assert_eq!(result.is_ok(), ok, "{what} step {step}: {result:?}");
            let system = stepper.integrable();
            if !ok {
                // C++ leaves the last iterate in the system.
                assert!(
                    matches!(result, Err(StepError::NotConverged(ref r)) if r.starts_with("residual test: |R| = "))
                );
                assert_eq!(system.position(), before.position());
                assert_eq!(system.velocity(), before.velocity());
                assert_eq!(system.time(), before.time());
                break;
            }
            let what = format!("{what} step {step}");
            worst.close(&[system.time()], &l.list(1), STATES, &what);
            worst.close(system.position(), &l.list(n), STATES, &what);
            worst.close(system.velocity(), &l.list(n), STATES, &what);
            let h = if index == 12 {
                stepper.internal_state().0
            } else {
                dt
            };
            forces = FORCES.max(4. * f64::EPSILON / (h * h));
            worst.close(system.acceleration(), &l.list(n), forces, &what);
            worst.close(system.multipliers(), &l.list(m), forces, &what);
            let counts = [stepper.step_counts(), stepper.total_counts()].concat();
            assert_eq!(
                counts,
                l.list(6).iter().map(|&v| v as usize).collect::<Vec<_>>(),
                "{what}"
            );
            assert_eq!(stepper.num_terminated(), l.index(), "{what}");
            // The rate is a quotient of logarithms of corrections that end at rounding error.
            let rate = l.next();
            assert!(
                !rate.is_finite() || rate == stepper.convergence_rate() || index == 12,
                "{what}"
            );
            let (h, successes) = (l.next(), l.index());
            if (6..13).contains(&index) {
                worst.close(&[stepper.internal_state().0], &[h], STATES, &what);
                assert_eq!(stepper.internal_state().1, successes, "{what}");
            }
            assert_eq!(system.steps(), step + 1);
        }
        if ok {
            assert_eq!(stepper.time(), stepper.integrable().time());
            if [0, 3, 4].contains(&index) {
                worst.close(stepper.state(), &l.list(2 * n), STATES, &what);
                worst.close(stepper.state_dt(), &l.list(2 * n), FORCES, &what);
                assert!(stepper.state_pos().is_empty());
            } else {
                worst.close(stepper.state_pos(), &l.list(n), STATES, &what);
                worst.close(stepper.state_vel(), &l.list(n), STATES, &what);
                if !(6..=10).contains(&index) {
                    worst.close(stepper.state_acc(), &l.list(n), forces, &what);
                }
            }
            worst.close(stepper.lagrange_multipliers(), &l.list(m), forces, &what);
        }
        l.end(&what);
        same_text(&log, text[format!("1 {run}").as_str()], &what);
    }
    println!("{} values, largest error {:e}", worst.0, worst.1);
}

#[test]
fn static_analyses_match_compiled_chrono() {
    let (systems, text) = (systems(), sections());
    let mut worst = Worst::default();
    for mut l in rows(2.) {
        let run = l.index();
        let mut s = systems[l.index()].clone();
        let (kind, max_iterations, residual) = (l.index(), l.index(), l.flag());
        let (relative, absolute) = (l.next(), l.next());
        let (steps, delay, growth, damping) = (l.index(), l.next(), l.next(), l.next());
        let adaptive = (delay >= 0.).then_some((delay as usize, growth));
        if kind > 0 {
            for c in &mut s.constraints {
                if matches!(c, NetworkConstraint::Velocity { .. }) {
                    *c = NetworkConstraint::Position {
                        terms: vec![(3, 1.)],
                        offset: 0.05,
                        rate: 0.25,
                    };
                }
            }
        }
        let class = match kind {
            0 => StaticKind::Linear,
            1 => StaticKind::Nonlinear { max_iterations },
            2 | 3 => StaticKind::Rheonomic {
                max_iterations,
                automatic: kind == 3,
            },
            _ => StaticKind::Incremental {
                steps,
                max_iterations,
                damping,
                adaptive,
            },
        };
        let mut solver = StaticSolver::new(class, s.network()).unwrap();
        assert_eq!(solver.kind(), class);
        solver.set_verbose(true);
        solver.compiled_quirks = true;
        solver
            .set_tolerance(if residual {
                StaticTolerance::Residual(absolute)
            } else {
                StaticTolerance::Correction { relative, absolute }
            })
            .unwrap();
        let mut last = 1.;
        match kind {
            0 | 1 | 3 => solver.solve().unwrap(),
            _ => solver
                .solve_with(|event, system| match event {
                    StaticEvent::Iteration(_) => {
                        let n = system.num_velocities();
                        let (x, t) = (system.position().to_vec(), system.time());
                        let v: Vec<f64> = (0..n).map(|i| 0.1 * (i as f64 + 1.)).collect();
                        let a: Vec<f64> = (0..n).map(|i| 0.5 - 0.3 * i as f64).collect();
                        system.state_scatter(&x, &v, t, false);
                        system.state_scatter_acceleration(&a);
                    }
                    StaticEvent::Load { scale, .. } => {
                        system.scale_loads(scale / last);
                        last = scale;
                    }
                })
                .unwrap(),
        }
        let what = format!("static {run} kind {kind}");
        let (n, m) = (s.masses.len(), s.constraints.len());
        worst.close(solver.state_pos(), &l.list(n), STATES, &what);
        worst.close(solver.lagrange_multipliers(), &l.list(m), FORCES, &what);
        worst.close(solver.integrable().velocity(), &l.list(n), FORCES, &what);
        worst.close(solver.integrable().acceleration(), &l.list(n), 1e-6, &what); // differences over 1e-5
        assert_eq!(solver.integrable().steps(), l.index(), "{what}");
        assert_eq!(solver.integrable().position(), solver.state_pos());
        l.end(&what);
        let log = text[format!("2 {run}").as_str()];
        same_text(solver.log(), log, &what);
        if kind > 0 && kind < 4 {
            assert_eq!(solver.converged(), log.contains("+++"), "{what}");
        }
    }
    println!("{} values, largest error {:e}", worst.0, worst.1);
}

#[test]
fn assemblies_match_compiled_chrono() {
    let systems = systems();
    let mut worst = Worst::default();
    for mut l in rows(3.) {
        let what = format!("assembly {}", l.index());
        let mut s = systems[l.index()].clone();
        s.x[0] += 0.03;
        s.v[1] += 0.2;
        let level = AssemblyLevel::from_mask(l.index() as u32).unwrap();
        let settings = AssemblySettings {
            dt: l.next(),
            max_iterations: l.index(),
            relative_tolerance_update: l.next(),
            absolute_tolerance_update: l.next(),
            absolute_tolerance_residual: l.next(),
            bias_interval: l.next(),
        };
        let mut solver = StaticSolver::new(StaticKind::Linear, s.network()).unwrap();
        let exit = solver.assemble(level, settings).unwrap();
        let flags = [
            AssemblyExit::NotConverged,
            AssemblyExit::Success,
            AssemblyExit::AbsTolResidual,
            AssemblyExit::RelTolUpdate,
            AssemblyExit::AbsTolUpdate,
        ];
        assert_eq!(exit, flags[l.index()], "{what}");
        assert_eq!(solver.iterations(), l.index(), "{what}");
        let (n, m) = (s.masses.len(), s.constraints.len());
        let system = solver.integrable();
        worst.close(system.position(), &l.list(n), STATES, &what);
        worst.close(system.velocity(), &l.list(n), STATES, &what);
        // Second differences over 1e-6 s and a division by the step of 1e-7 s.
        worst.close(system.acceleration(), &l.list(n), 1e-7, &what);
        worst.close(solver.lagrange_multipliers(), &l.list(m), 1e-7, &what);
        assert_eq!(
            [solver.state_pos(), solver.state_vel()],
            [system.position(), system.velocity()]
        );
        if level as u16 & 4 != 0 {
            assert_eq!(solver.state_acc(), system.acceleration());
        }
        l.end(&what);
    }
    println!("{} values, largest error {:e}", worst.0, worst.1);
}

#[test]
fn derivatives_names_and_archives() {
    let systems = systems();
    for mut l in rows(4.) {
        let mut n = systems[l.index()].network();
        let size = n.num_velocities();
        let a: Vec<f64> = (0..size).map(|i| 0.25 * i as f64 - 0.1).collect();
        n.state_scatter_acceleration(&a);
        let mut d = vec![0.; 2 * size];
        n.state_gather_derivative(&mut d).unwrap();
        assert_eq!(d[size..], l.list(size));
        assert_eq!(d[..size], *n.velocity());
        assert_eq!(
            n.state_gather_derivative(&mut d[1..]),
            Err(LinearError::InvalidInput)
        );
    }
    let names: Vec<&str> = sections()["types"].lines().collect();
    assert_eq!(names, KINDS);
    assert_eq!(TimestepperKind::parse("EULER"), None);
    let json = include_str!("timestepper-user.json");
    let mut custom = Timestepper::new(
        TimestepperKind::parse("CUSTOM").unwrap(),
        systems[0].network(),
    )
    .unwrap();
    custom.read_base_archive(json).unwrap();
    assert!(custom.is_verbose());
    let clean = |s: &str| s.split_whitespace().collect::<String>();
    assert_eq!(clean(&custom.base_archive_json().unwrap()), clean(json));
    let mut hht =
        Timestepper::new(TimestepperKind::Hht { alpha: -0.1 }, systems[0].network()).unwrap();
    assert!(hht.read_base_archive(json).is_none());
    assert!(custom
        .read_base_archive(&json.replace("CUSTOM", "HHT"))
        .is_none());
    assert!(custom
        .read_base_archive(&json.replace(": 0", ": 1"))
        .is_none());
    assert!(!hht.is_verbose());
}

#[test]
fn refused_inputs_and_replaced_systems() {
    let data = &systems()[1];
    for kind in [
        TimestepperKind::Newmark {
            gamma: 0.4,
            beta: 0.3,
        },
        TimestepperKind::Newmark {
            gamma: 0.6,
            beta: 0.,
        },
        TimestepperKind::Hht { alpha: 0.1 },
        TimestepperKind::ExplicitProjected {
            method: ExplicitMethod::Heun,
            stabilization: 2.,
            recovery_speed: 0.,
        },
    ] {
        assert!(Timestepper::new(kind, data.network()).is_err());
    }
    let mut s = Timestepper::new(TimestepperKind::EulerImplicit, data.network()).unwrap();
    for dt in [0., -1., f64::NAN] {
        assert_eq!(
            s.advance(dt),
            Err(StepError::Solver(LinearError::InvalidInput))
        );
    }
    let defaults = *s.controls();
    assert!(s
        .set_controls(ImplicitControls {
            max_iterations: 0,
            ..defaults
        })
        .is_err());
    assert!(s
        .set_controls(ImplicitControls {
            state_tolerance: 0.,
            ..defaults
        })
        .is_err());
    assert!(s.set_recovery_speed(Some(-1.)).is_err() && s.set_internal_state(0., 0).is_err());
    let bad = ConstraintPenalty {
        stiffness: -1.,
        damping: 0.,
        error: 0.,
    };
    assert!(s.set_constraints_as_penalty(Some(bad)).is_err());
    assert_eq!(*s.controls(), defaults);
    // Two equal constraints make the matrix singular: the step fails and the system stays.
    let mut twice = data.clone();
    twice.constraints.push(twice.constraints[0].clone());
    let old = s.set_integrable(twice.network());
    assert_eq!(old.position(), data.x);
    assert!(matches!(s.advance(0.01), Err(StepError::Solver(_))));
    assert_eq!(s.integrable().position(), data.x);
    s.set_integrable(data.network());
    s.advance(0.01).unwrap();
    assert_eq!(s.into_integrable().steps(), 1);
    // A step that needs more trial steps than allowed.
    let mut hht = Timestepper::new(TimestepperKind::Hht { alpha: -0.2 }, data.network()).unwrap();
    hht.set_controls(ImplicitControls {
        max_trials: 3,
        max_iterations: 1,
        ..defaults
    })
    .unwrap();
    assert!(matches!(hht.advance(0.1), Err(StepError::MinimumStep(_))));
    assert_eq!(
        (hht.integrable().position(), hht.integrable().time()),
        (&data.x[..], 0.)
    );
    // Static analyses.
    let incremental = StaticKind::Incremental {
        steps: 2,
        max_iterations: 5,
        damping: 1.,
        adaptive: None,
    };
    let mut solver = StaticSolver::new(incremental, data.network()).unwrap();
    assert_eq!(solver.solve(), Err(LinearError::InvalidInput));
    assert!(solver.set_tolerance(StaticTolerance::Residual(0.)).is_err());
    assert!(StaticSolver::new(
        StaticKind::Nonlinear {
            max_iterations: 1 << 20
        },
        data.network()
    )
    .is_err());
    assert!(solver
        .assemble(
            AssemblyLevel::Full,
            AssemblySettings {
                dt: 0.,
                ..Default::default()
            }
        )
        .is_err());
    // Network data.
    let link = NetworkLink {
        first: 1,
        second: None,
        stiffness: 1.,
        cubic: 0.,
        damping: 0.,
    };
    assert!(Network::new(vec![1.], vec![link], vec![], vec![]).is_err());
    assert!(Network::new(vec![0.], vec![], vec![], vec![]).is_err());
    let circle = NetworkConstraint::Distance {
        coordinates: vec![0],
        length: 0.,
    };
    assert!(Network::new(vec![1.], vec![], vec![], vec![circle]).is_err());
    let mut n = data.network();
    assert!(n.set_state(&[0.], &[0.], 0.).is_err());
}

#[test]
fn the_adaptive_factor_can_be_turned_off() {
    // SetAdaptiveNewtonOFF has no effect in C++: the growth of the residual still halves the correction there.
    let data = &systems()[0];
    let kind = StaticKind::Incremental {
        steps: 1,
        max_iterations: 12,
        damping: 1.9,
        adaptive: None,
    };
    let run = |quirks: bool| {
        let mut solver = StaticSolver::new(kind, data.network()).unwrap();
        solver
            .set_tolerance(StaticTolerance::Residual(1e-30))
            .unwrap();
        solver.set_verbose(true);
        solver.compiled_quirks = quirks;
        solver
            .solve_with(|event, system| {
                if let StaticEvent::Load { .. } = event {
                    system.scale_loads(50.);
                }
            })
            .unwrap();
        solver.log().to_owned()
    };
    assert!(!run(false).contains("Diverges!"));
    assert!(!run(false).contains("adaptive"));
    assert!(run(true).contains("Diverges!"));
}

#[test]
fn the_text_of_a_call_is_bounded() {
    let data = &systems()[0];
    let kind = StaticKind::Incremental {
        steps: 1000,
        max_iterations: 60,
        damping: 1e-9,
        adaptive: None,
    };
    let mut solver = StaticSolver::new(kind, data.network()).unwrap();
    solver
        .set_tolerance(StaticTolerance::Residual(1e-12))
        .unwrap();
    solver.set_verbose(true);
    solver.solve_with(|_, _| {}).unwrap();
    assert!(solver.log().len() >= 1 << 20 && solver.log().len() < (1 << 20) + 200);
    let mut stepper =
        Timestepper::new(TimestepperKind::Hht { alpha: -0.2 }, data.network()).unwrap();
    let controls = ImplicitControls {
        state_tolerance: 1e-300,
        relative_tolerance: 0.,
        step_control: false,
        ..Default::default()
    };
    stepper
        .set_controls(ImplicitControls {
            max_iterations: 12_000,
            ..controls
        })
        .unwrap();
    stepper.set_verbose(true);
    let _ = stepper.advance(0.01);
    assert!(stepper.log().len() < (1 << 20) + 1000);
}
