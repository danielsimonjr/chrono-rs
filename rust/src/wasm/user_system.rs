//! One timestepper and one static solver per Wasm instance, on a system given by data (timestepper::Network).
use super::geometry::{index, DATA, INPUT};
use crate::constrained_hht::{AssemblyLevel, AssemblySettings, JacobianUpdate};
use crate::timestepper::{
    ConstraintPenalty, Integrable, Network, NetworkConstraint, NetworkLink, NetworkLoad,
    StaticEvent, StaticKind, StaticSolver, StepError, Timestepper, TimestepperKind,
};
use crate::truss::StaticTolerance;
use std::cell::RefCell;

thread_local! {
    static STEPPER: RefCell<Option<Timestepper<Network>>> = const { RefCell::new(None) };
    static STATICS: RefCell<Option<StaticSolver<Network>>> = const { RefCell::new(None) };
}

struct Input<'a>(&'a [f64]);

impl Input<'_> {
    fn next(&mut self) -> Option<f64> {
        let (&first, rest) = self.0.split_first()?;
        self.0 = rest;
        Some(first)
    }
    fn index(&mut self) -> Option<usize> {
        index(self.next()?)
    }
    fn list(&mut self, n: usize) -> Option<Vec<f64>> {
        let (head, tail) = self.0.split_at_checked(n)?;
        self.0 = tail;
        Some(head.to_vec())
    }
    /// A count of items that take at least `width` values each.
    fn count(&mut self, width: usize) -> Option<usize> {
        let n = self.index()?;
        (n.checked_mul(width)? <= self.0.len()).then_some(n)
    }
}

/// The count of masses and the masses; the count of links and (first, second or -1, stiffness, cubic, damping); the count of loads
/// and (coordinate, constant, amplitude, angular frequency); the count of constraints and (type, count of terms, terms, a, b) with
/// type 0 a position (offset a, rate b), 1 a distance (length a) and 2 a velocity (speed a); the time, positions and velocities.
fn network(data: &[f64]) -> Option<Network> {
    let mut input = Input(data);
    let n = input.count(1)?;
    let masses = input.list(n)?;
    let links = (0..input.count(5)?)
        .map(|_| {
            Some(NetworkLink {
                first: input.index()?,
                second: match input.next()? {
                    -1. => None,
                    j => Some(index(j)?),
                },
                stiffness: input.next()?,
                cubic: input.next()?,
                damping: input.next()?,
            })
        })
        .collect::<Option<_>>()?;
    let loads = (0..input.count(4)?)
        .map(|_| {
            Some(NetworkLoad {
                coordinate: input.index()?,
                constant: input.next()?,
                amplitude: input.next()?,
                angular_frequency: input.next()?,
            })
        })
        .collect::<Option<_>>()?;
    let constraints = (0..input.count(4)?)
        .map(|_| {
            let kind = input.index()?;
            let terms: Vec<(usize, f64)> = (0..input.count(2)?)
                .map(|_| Some((input.index()?, input.next()?)))
                .collect::<Option<_>>()?;
            let (a, b) = (input.next()?, input.next()?);
            Some(match kind {
                0 => NetworkConstraint::Position {
                    terms,
                    offset: a,
                    rate: b,
                },
                1 => NetworkConstraint::Distance {
                    coordinates: terms.iter().map(|t| t.0).collect(),
                    length: a,
                },
                2 => NetworkConstraint::Velocity { terms, speed: a },
                _ => return None,
            })
        })
        .collect::<Option<_>>()?;
    let time = input.next()?;
    let (x, v) = (input.list(n)?, input.list(n)?);
    if !input.0.is_empty() {
        return None;
    }
    let mut network = Network::new(masses, links, loads, constraints).ok()?;
    network.set_state(&x, &v, time).ok()?;
    Some(network)
}

fn output(values: Option<Vec<f64>>) -> usize {
    values.map_or(0, |v| {
        let n = v.len();
        DATA.set(v);
        n
    })
}

fn text(value: Option<String>) -> i32 {
    value.map_or(-1, |s| {
        let n = i32::try_from(s.len()).unwrap_or(-1);
        INPUT.set(s.into_bytes());
        n
    })
}

/// A timestepper of the type named in the text input for the system in the input. `a` and `b` are gamma and beta of NEWMARK, alpha of
/// HHT, or the stabilization factor and the recovery speed of CUSTOM (ChTimestepperExplicitProjected).
#[no_mangle]
pub extern "C" fn user_stepper_new(a: f64, b: f64) -> bool {
    let stepper = INPUT.with_borrow(|name| {
        let kind = match TimestepperKind::parse(std::str::from_utf8(name).ok()?)? {
            TimestepperKind::Newmark { .. } => TimestepperKind::Newmark { gamma: a, beta: b },
            TimestepperKind::Hht { .. } => TimestepperKind::Hht { alpha: a },
            TimestepperKind::ExplicitProjected { method, .. } => {
                TimestepperKind::ExplicitProjected {
                    method,
                    stabilization: a,
                    recovery_speed: b,
                }
            }
            kind => kind,
        };
        let mut stepper = Timestepper::new(kind, DATA.with_borrow(|data| network(data))?).ok()?;
        let controls = crate::timestepper::ImplicitControls {
            max_trials: 10_000,
            ..Default::default()
        };
        stepper.set_controls(controls).ok()?;
        Some(stepper)
    });
    STEPPER.set(stepper);
    STEPPER.with_borrow(Option::is_some)
}

/// Settings: 0 to 11 the fields of ImplicitControls in their order (iterations at most 1000), 12 the penalty stiffness or -1, 13 the
/// recovery speed or -1, 14 verbose, 15 report a change of the system to the next step, 16 the internal step size and `b` its count of
/// successful steps.
#[no_mangle]
pub extern "C" fn user_stepper_set(field: u32, value: f64, b: f64) -> bool {
    STEPPER
        .with_borrow_mut(|s| {
            let s = s.as_mut()?;
            let mut c = *s.controls();
            let flag = value != 0.;
            match field {
                0 => c.max_iterations = index(value).filter(|&n| n <= 1000)?,
                1 => c.relative_tolerance = value,
                2 => c.state_tolerance = value,
                3 => c.multiplier_tolerance = value,
                4 => {
                    c.jacobian_update = match index(value)? {
                        0 => JacobianUpdate::EveryIteration,
                        1 => JacobianUpdate::EveryStep,
                        2 => JacobianUpdate::Never,
                        3 => JacobianUpdate::Automatic,
                        _ => return None,
                    }
                }
                5 => c.accept_terminated = flag,
                6 => c.step_control = flag,
                7 => c.min_step = value,
                8 => c.max_iterations_success = index(value)?,
                9 => c.successful_steps = index(value)?,
                10 => c.increase_factor = value,
                11 => c.decrease_factor = value,
                12 => {
                    let penalty = (value != -1.).then_some(ConstraintPenalty {
                        stiffness: value,
                        ..Default::default()
                    });
                    return s.set_constraints_as_penalty(penalty).ok();
                }
                13 => return s.set_recovery_speed((value != -1.).then_some(value)).ok(),
                14 => s.set_verbose(flag),
                15 => s.integrable_mut().set_modified(flag),
                16 => return s.set_internal_state(value, index(b)?).ok(),
                _ => return None,
            }
            s.set_controls(c).ok()
        })
        .is_some()
}

/// Advance by `dt` seconds: 0 refused or a failed solve, 1 done, 2 not converged. The system keeps its state unless the step is done.
#[no_mangle]
pub extern "C" fn user_stepper_advance(dt: f64) -> u32 {
    STEPPER.with_borrow_mut(|s| match s.as_mut().map(|s| s.advance(dt)) {
        Some(Ok(())) => 1,
        Some(Err(StepError::NotConverged(_) | StepError::MinimumStep(_))) => 2,
        _ => 0,
    })
}

fn system_state(n: &Network) -> Vec<f64> {
    let mut v = [n.position().len(), n.multipliers().len()]
        .into_iter()
        .map(|n| n as f64)
        .collect::<Vec<_>>();
    v.extend([n.time(), n.steps() as f64]);
    for part in [
        n.position(),
        n.velocity(),
        n.acceleration(),
        n.multipliers(),
    ] {
        v.extend_from_slice(part);
    }
    v
}

/// Queries: 0 the system [n, m, time, steps, x, v, a, multipliers]; 1 [the counts of the last step, the totals, terminated solves,
/// convergence rate, internal step size, its successes, verbose, time]; 2 to 7 a length and the vector: positions, velocities, accelerations,
/// packed state, packed derivative and multipliers of the timestepper; 8 the packed derivative of the system.
#[no_mangle]
pub extern "C" fn user_stepper_get(field: u32) -> usize {
    output(STEPPER.with_borrow(|s| {
        let s = s.as_ref()?;
        let vector = |v: &[f64]| {
            std::iter::once(v.len() as f64)
                .chain(v.iter().copied())
                .collect()
        };
        Some(match field {
            0 => system_state(s.integrable()),
            1 => {
                let mut v: Vec<f64> = [s.step_counts(), s.total_counts()]
                    .concat()
                    .into_iter()
                    .map(|n| n as f64)
                    .collect();
                let (h, successes) = s.internal_state();
                v.extend([
                    s.num_terminated() as f64,
                    s.convergence_rate(),
                    h,
                    successes as f64,
                ]);
                v.extend([f64::from(s.is_verbose()), s.time()]);
                v
            }
            2 => vector(s.state_pos()),
            3 => vector(s.state_vel()),
            4 => vector(s.state_acc()),
            5 => vector(s.state()),
            6 => vector(s.state_dt()),
            7 => vector(s.lagrange_multipliers()),
            8 => {
                let mut d = vec![0.; 2 * s.integrable().num_velocities()];
                s.integrable().state_gather_derivative(&mut d).ok()?;
                vector(&d)
            }
            _ => return None,
        })
    }))
}

/// SetIntegrable: replace the system by the one in the input.
#[no_mangle]
pub extern "C" fn user_stepper_replace() -> bool {
    STEPPER
        .with_borrow_mut(|s| {
            let next = DATA.with_borrow(|data| network(data))?;
            s.as_mut()?.set_integrable(next);
            Some(())
        })
        .is_some()
}

/// Text 0 is the log of the last step, 1 the ChTimestepper archive.
#[no_mangle]
pub extern "C" fn user_stepper_text(field: u32) -> i32 {
    text(STEPPER.with_borrow(|s| {
        let s = s.as_ref()?;
        if field == 0 {
            Some(s.log().to_owned())
        } else {
            s.base_archive_json()
        }
    }))
}

/// ChTimestepper::ArchiveIn from the text input.
#[no_mangle]
pub extern "C" fn user_stepper_read() -> bool {
    INPUT
        .with_borrow(|json| {
            let json = std::str::from_utf8(json).ok()?;
            STEPPER.with_borrow_mut(|s| s.as_mut()?.read_base_archive(json))
        })
        .is_some()
}

/// A static solver for the system in the input. Kind 0 linear, 1 nonlinear, 2 rheonomic, 3 rheonomic with automatic speeds, 4 incremental
/// with `steps`, `damping`, and the adaptive factor after `delay` corrections (-1 for none) for the growth `growth`. At most 1000 iterations and
/// 1000 steps.
#[no_mangle]
pub extern "C" fn user_static_new(
    kind: u32,
    max_iterations: usize,
    steps: usize,
    delay: i32,
    growth: f64,
    damping: f64,
) -> bool {
    let solver = DATA.with_borrow(|data| {
        if max_iterations > 1000 || steps > 1000 {
            return None;
        }
        let kind = match kind {
            0 => StaticKind::Linear,
            1 => StaticKind::Nonlinear { max_iterations },
            2 | 3 => StaticKind::Rheonomic {
                max_iterations,
                automatic: kind == 3,
            },
            4 => StaticKind::Incremental {
                steps,
                max_iterations,
                damping,
                adaptive: usize::try_from(delay).ok().map(|delay| (delay, growth)),
            },
            _ => return None,
        };
        StaticSolver::new(kind, network(data)?).ok()
    });
    STATICS.set(solver);
    STATICS.with_borrow(Option::is_some)
}

/// SetResidualTolerance(absolute) or SetCorrectionTolerance(relative, absolute), verbosity and compiled quirks.
#[no_mangle]
pub extern "C" fn user_static_set(
    residual: bool,
    relative: f64,
    absolute: f64,
    verbose: bool,
    quirks: bool,
) -> bool {
    STATICS
        .with_borrow_mut(|s| {
            let s = s.as_mut()?;
            let tolerance = if residual {
                StaticTolerance::Residual(absolute)
            } else {
                StaticTolerance::Correction { relative, absolute }
            };
            s.set_tolerance(tolerance).ok()?;
            s.set_verbose(verbose);
            s.compiled_quirks = quirks;
            Some(())
        })
        .is_some()
}

/// StaticAnalysis. A rheonomic analysis of kind 2 takes the velocities and accelerations of every iteration from the input. An
/// incremental one scales the loads of the system.
#[no_mangle]
pub extern "C" fn user_static_solve() -> bool {
    STATICS
        .with_borrow_mut(|s| {
            let s = s.as_mut()?;
            let n = s.integrable().num_velocities();
            let motion = DATA.with_borrow(Vec::clone);
            match s.kind() {
                StaticKind::Rheonomic {
                    automatic: false, ..
                } => {
                    if motion.len() != 2 * n || motion.iter().any(|v| !v.is_finite()) {
                        return None;
                    }
                    s.solve_with(|_, system| {
                        let (x, t) = (system.position().to_vec(), system.time());
                        system.state_scatter(&x, &motion[..n], t, false);
                        system.state_scatter_acceleration(&motion[n..]);
                    })
                    .ok()
                }
                StaticKind::Incremental { .. } => {
                    let mut last = 1.;
                    s.solve_with(|event, system| {
                        if let StaticEvent::Load { scale, .. } = event {
                            system.scale_loads(scale / last);
                            last = scale;
                        }
                    })
                    .ok()
                }
                _ => s.solve().ok(),
            }
        })
        .is_some()
}

/// AssemblyAnalysis at the level mask. Returns 1 plus the exit flag, or 0.
#[no_mangle]
pub extern "C" fn user_static_assemble(
    level: u32,
    dt: f64,
    max_iterations: usize,
    relative: f64,
    absolute: f64,
    residual: f64,
    bias: f64,
) -> u32 {
    STATICS
        .with_borrow_mut(|s| {
            let settings = AssemblySettings {
                dt,
                max_iterations: Some(max_iterations).filter(|&n| n <= 1000)?,
                relative_tolerance_update: relative,
                absolute_tolerance_update: absolute,
                absolute_tolerance_residual: residual,
                bias_interval: bias,
            };
            let exit = s
                .as_mut()?
                .assemble(AssemblyLevel::from_mask(level)?, settings)
                .ok()?;
            Some(1 + exit as u32)
        })
        .unwrap_or(0)
}

/// Query 0 is the system as in [user_stepper_get], 1 [iterations, converged], 2 the multipliers of the analysis with their count.
#[no_mangle]
pub extern "C" fn user_static_get(field: u32) -> usize {
    output(STATICS.with_borrow(|s| {
        let s = s.as_ref()?;
        Some(match field {
            0 => system_state(s.integrable()),
            1 => vec![s.iterations() as f64, f64::from(s.converged())],
            2 => {
                let l = s.lagrange_multipliers();
                std::iter::once(l.len() as f64)
                    .chain(l.iter().copied())
                    .collect()
            }
            _ => return None,
        })
    }))
}

/// The text of the last analysis.
#[no_mangle]
pub extern "C" fn user_static_log() -> i32 {
    text(STATICS.with_borrow(|s| Some(s.as_ref()?.log().to_owned())))
}
