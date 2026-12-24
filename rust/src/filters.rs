// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Time-domain filters from `src/chrono/utils/ChFilters.{h,cpp}`.
//!
//! Analogue filters (`ChFilterI`, `ChFilterD`, `ChFilterPT1`, `ChFilterPD1`,
//! `ChFilterPDT1`), Butterworth sections, running and centered averages, the
//! ISO 2631-1 acceleration-velocity and upward-step stages, the vertical
//! absorbed-power filter and the two motion-law filters. Every sample interval
//! is in seconds and every corner frequency is in hertz. A constructor rejects
//! a nonpositive or nonfinite interval. A `filter` call with a nonfinite input,
//! or one whose output would overflow, returns NaN and leaves the state intact.
//!
//! The ISO 2631-1 weightings `Wk`, `Wd` and `Wf` are [`crate::vibration::Filter`].

use crate::vibration::{power_filter, Section};
use std::f64::consts::{PI, TAU};

fn valid_step(step: f64) -> bool {
    step.is_finite() && step > 0.
}

/// Signum as in `ChSignum`: -1, 0 or 1.
fn sign(x: f64) -> f64 {
    f64::from(i8::from(x > 0.) - i8::from(x < 0.))
}

/// Apply `compute` and commit the state only when the output is finite.
fn commit<S: Copy>(state: &mut S, input: f64, compute: impl FnOnce(S) -> (S, f64)) -> f64 {
    if !input.is_finite() {
        return f64::NAN;
    }
    let (next, output) = compute(*state);
    if !output.is_finite() {
        return f64::NAN;
    }
    *state = next;
    output
}

#[derive(Clone, Copy, Debug)]
struct Memory {
    input: f64,
    output: f64,
}

/// ChAnalogueFilter: the interface of the single-input filters ChFilterI,
/// ChFilterD, ChFilterPT1, ChFilterPD1 and ChFilterPDT1. Each type is built
/// configured, so there is no unconfigured state.
pub trait AnalogueFilter {
    /// Reset: clears the history; the coefficients stay.
    fn reset(&mut self);
    /// Filter: one sample in, one sample out.
    fn filter(&mut self, u: f64) -> f64;
}

macro_rules! analogue {
    ($($t:ty),+) => {$(
        impl AnalogueFilter for $t {
            fn reset(&mut self) {
                <$t>::reset(self)
            }
            fn filter(&mut self, u: f64) -> f64 {
                <$t>::filter(self, u)
            }
        }
    )+};
}

/// `ChFilterI`: trapezoidal integral, H(s) = 1 / (Ti s).
#[derive(Clone, Copy, Debug)]
pub struct IntegralFilter {
    step: f64,
    ti: f64,
    memory: Memory,
}

impl IntegralFilter {
    /// Pass the step in seconds and the integral time constant `Ti`, nonzero.
    pub fn new(step: f64, ti: f64) -> Option<Self> {
        (valid_step(step) && ti.is_finite() && ti != 0.).then_some(Self {
            step,
            ti,
            memory: Memory {
                input: 0.,
                output: 0.,
            },
        })
    }
    pub fn reset(&mut self) {
        self.memory = Memory {
            input: 0.,
            output: 0.,
        };
    }
    pub fn filter(&mut self, u: f64) -> f64 {
        let (step, ti) = (self.step, self.ti);
        commit(&mut self.memory, u, |m| {
            let y = m.output + (u + m.input) * step / (2.0 * ti);
            (
                Memory {
                    input: u,
                    output: y,
                },
                y,
            )
        })
    }
}

/// `ChFilterD`: backward difference, H(s) = Td s.
#[derive(Clone, Copy, Debug)]
pub struct DerivativeFilter {
    step: f64,
    td: f64,
    memory: Memory,
}

impl DerivativeFilter {
    pub fn new(step: f64, td: f64) -> Option<Self> {
        (valid_step(step) && td.is_finite()).then_some(Self {
            step,
            td,
            memory: Memory {
                input: 0.,
                output: 0.,
            },
        })
    }
    pub fn reset(&mut self) {
        self.memory = Memory {
            input: 0.,
            output: 0.,
        };
    }
    pub fn filter(&mut self, u: f64) -> f64 {
        let (step, td) = (self.step, self.td);
        commit(&mut self.memory, u, |m| {
            let y = (u - m.input) * td / step;
            (
                Memory {
                    input: u,
                    output: y,
                },
                y,
            )
        })
    }
}

/// `ChFilterPT1`: first-order lag, H(s) = K / (T1 s + 1).
#[derive(Clone, Copy, Debug)]
pub struct Pt1Filter {
    step: f64,
    t1: f64,
    gain: f64,
    memory: Memory,
}

impl Pt1Filter {
    /// `t1 + step` must be nonzero, as in the update `step / (t1 + step)`.
    pub fn new(step: f64, t1: f64, gain: f64) -> Option<Self> {
        (valid_step(step) && t1.is_finite() && gain.is_finite() && t1 + step != 0.).then_some(
            Self {
                step,
                t1,
                gain,
                memory: Memory {
                    input: 0.,
                    output: 0.,
                },
            },
        )
    }
    pub fn reset(&mut self) {
        self.memory = Memory {
            input: 0.,
            output: 0.,
        };
    }
    pub fn filter(&mut self, u: f64) -> f64 {
        let (step, t1, gain) = (self.step, self.t1, self.gain);
        commit(&mut self.memory, u, |m| {
            let y = m.output + (gain * u - m.output) * step / (t1 + step);
            (
                Memory {
                    input: u,
                    output: y,
                },
                y,
            )
        })
    }
}

/// `ChFilterPD1`: H(s) = Kd (Td1 s + 1), with a backward difference.
#[derive(Clone, Copy, Debug)]
pub struct Pd1Filter {
    step: f64,
    td1: f64,
    gain: f64,
    memory: Memory,
}

impl Pd1Filter {
    pub fn new(step: f64, td1: f64, gain: f64) -> Option<Self> {
        (valid_step(step) && td1.is_finite() && gain.is_finite()).then_some(Self {
            step,
            td1,
            gain,
            memory: Memory {
                input: 0.,
                output: 0.,
            },
        })
    }
    pub fn reset(&mut self) {
        self.memory = Memory {
            input: 0.,
            output: 0.,
        };
    }
    pub fn filter(&mut self, u: f64) -> f64 {
        let (step, td1, gain) = (self.step, self.td1, self.gain);
        commit(&mut self.memory, u, |m| {
            let y = gain * (u + (u - m.input) * td1 / step);
            (
                Memory {
                    input: u,
                    output: y,
                },
                y,
            )
        })
    }
}

/// `ChFilterPDT1`: H(s) = Kp (Td1 s + 1) / (T1 s + 1). The proportional
/// gain sits on the lag stage, as in `ChFilterPDT1::Config`.
#[derive(Clone, Copy, Debug)]
pub struct Pdt1Filter {
    pd1: Pd1Filter,
    pt1: Pt1Filter,
}

impl Pdt1Filter {
    pub fn new(step: f64, td1: f64, t1: f64, kp: f64) -> Option<Self> {
        Some(Self {
            pd1: Pd1Filter::new(step, td1, 1.)?,
            pt1: Pt1Filter::new(step, t1, kp)?,
        })
    }
    pub fn reset(&mut self) {
        self.pd1.reset();
        self.pt1.reset();
    }
    pub fn filter(&mut self, u: f64) -> f64 {
        let mut pd1 = self.pd1;
        let mut pt1 = self.pt1;
        let y = pt1.filter(pd1.filter(u));
        if y.is_nan() {
            return y;
        }
        self.pd1 = pd1;
        self.pt1 = pt1;
        y
    }
}

/// Which Butterworth response to build.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response {
    Lowpass,
    Highpass,
}

analogue!(
    IntegralFilter,
    DerivativeFilter,
    Pt1Filter,
    Pd1Filter,
    Pdt1Filter
);

/// `ChButterworthLowpass` and `ChButterworthHighpass` from bilinear-transform
/// biquads with an optional leading single pole.
#[derive(Clone, Debug)]
pub struct Butterworth {
    single: Option<Section<2>>,
    biquads: Vec<Section<3>>,
}

impl Butterworth {
    /// Poles are limited to 1..=6 as in Chrono. `fc` is the corner in hertz
    /// and must not be negative.
    pub fn new(response: Response, poles: u32, step: f64, fc: f64) -> Option<Self> {
        if !valid_step(step) || !fc.is_finite() || fc < 0. {
            return None;
        }
        let poles = poles.clamp(1, 6);
        let wc = fc * TAU;
        let t = step;
        let (n_biquad, n_single) = if poles == 1 {
            (0, 1)
        } else {
            (poles / 2, poles % 2)
        };
        let single = if n_single == 1 {
            let (b0, b1) = match response {
                Response::Lowpass => (t * wc, t * wc),
                Response::Highpass => (2.0, -2.0),
            };
            Some(Section::new([b0, b1], [t * wc + 2.0, t * wc - 2.0])?)
        } else {
            None
        };
        let biquads = (1..=n_biquad)
            .map(|k| {
                let q = -2.0
                    * (PI * (2.0 * f64::from(k) + f64::from(poles) - 1.0)
                        / (2.0 * f64::from(poles)))
                    .cos();
                let b = match response {
                    Response::Lowpass => [t * t * wc * wc, 2.0 * t * t * wc * wc, t * t * wc * wc],
                    Response::Highpass => [4.0, -8.0, 4.0],
                };
                Section::new(
                    b,
                    [
                        t * t * wc * wc + 2.0 * q * t * wc + 4.0,
                        2.0 * t * t * wc * wc - 8.0,
                        t * t * wc * wc - 2.0 * q * t * wc + 4.0,
                    ],
                )
            })
            .collect::<Option<Vec<_>>>()?;
        Some(Self { single, biquads })
    }

    pub fn reset(&mut self) {
        if let Some(s) = &mut self.single {
            s.reset();
        }
        for s in &mut self.biquads {
            s.reset();
        }
    }

    pub fn filter(&mut self, u: f64) -> f64 {
        if !u.is_finite() {
            return f64::NAN;
        }
        let (mut single, mut biquads) = (self.single, self.biquads.clone());
        let mut y = u;
        if let Some(s) = &mut single {
            y = s.filter(y);
        }
        for s in &mut biquads {
            y = s.filter(y);
        }
        if !y.is_finite() {
            return f64::NAN;
        }
        self.single = single;
        self.biquads = biquads;
        y
    }
}

/// `ChISO2631_1_AVTransition`: acceleration to velocity transition.
#[derive(Clone, Copy, Debug)]
pub struct AvTransition(Section<3>);

impl AvTransition {
    /// Two-corner form with `f3 = 0` (`Config(step, f4, Q4)`).
    pub fn new(step: f64, f4: f64, q4: f64) -> Option<Self> {
        if !valid_step(step) || !f4.is_finite() || !q4.is_finite() {
            return None;
        }
        let (ts, w4) = (step, TAU * f4);
        Some(Self(Section::new(
            [
                q4 * ts * ts * w4 * w4,
                2.0 * q4 * ts * ts * w4 * w4,
                q4 * ts * ts * w4 * w4,
            ],
            [
                q4 * ts * ts * w4 * w4 + 2.0 * ts * w4 + 4.0 * q4,
                2.0 * q4 * ts * ts * w4 * w4 - 8.0 * q4,
                q4 * ts * ts * w4 * w4 - 2.0 * ts * w4 + 4.0 * q4,
            ],
        )?))
    }

    /// Three-corner form (`Config(step, f3, f4, Q4)`). `f3` must be positive.
    pub fn with_f3(step: f64, f3: f64, f4: f64, q4: f64) -> Option<Self> {
        if !valid_step(step) || !f3.is_finite() || !f4.is_finite() || !q4.is_finite() {
            return None;
        }
        let (ts, w3, w4) = (step, TAU * f3, TAU * f4);
        Some(Self(Section::new(
            [
                q4 * ts * w4 * w4 * (ts * w3 + 2.0),
                q4 * ts * w4 * w4 * (ts * w3 - 2.0) + q4 * ts * w4 * w4 * (ts * w3 + 2.0),
                q4 * ts * w4 * w4 * (ts * w3 - 2.0),
            ],
            [
                w3 * (q4 * ts * ts * w4 * w4 + 2.0 * ts * w4 + 4.0 * q4),
                -w3 * (8.0 * q4 - 2.0 * q4 * ts * ts * w4 * w4),
                w3 * (q4 * ts * ts * w4 * w4 - 2.0 * ts * w4 + 4.0 * q4),
            ],
        )?))
    }

    pub fn reset(&mut self) {
        self.0.reset();
    }

    pub fn filter(&mut self, u: f64) -> f64 {
        self.0.filter_checked(u)
    }
}

/// `ChISO2631_1_UpwardStep`: the f5/f6 stage of `Wk` and `Wf`.
#[derive(Clone, Copy, Debug)]
pub struct UpwardStep(Section<3>);

impl UpwardStep {
    pub fn new(step: f64, f5: f64, f6: f64, q5: f64, q6: f64) -> Option<Self> {
        if !valid_step(step) || ![f5, f6, q5, q6].into_iter().all(f64::is_finite) {
            return None;
        }
        let (ts, w5, w6) = (step, TAU * f5, TAU * f6);
        Some(Self(Section::new(
            [
                q6 * (q5 * ts * ts * w5 * w5 + 2.0 * ts * w5 + 4.0 * q5),
                -q6 * (8.0 * q5 - 2.0 * q5 * ts * ts * w5 * w5),
                q6 * (q5 * ts * ts * w5 * w5 - 2.0 * ts * w5 + 4.0 * q5),
            ],
            [
                q5 * (q6 * ts * ts * w6 * w6 + 2.0 * ts * w6 + 4.0 * q6),
                -q5 * (8.0 * q6 - 2.0 * q6 * ts * ts * w6 * w6),
                q5 * (q6 * ts * ts * w6 * w6 - 2.0 * ts * w6 + 4.0 * q6),
            ],
        )?))
    }

    pub fn reset(&mut self) {
        self.0.reset();
    }

    pub fn filter(&mut self, u: f64) -> f64 {
        self.0.filter_checked(u)
    }
}

/// `ChAbsorbedPowerVertical`: input in ft/s², output scaled for the power integral.
#[derive(Clone, Copy, Debug)]
pub struct AbsorbedPowerVertical(Section<4>);

impl AbsorbedPowerVertical {
    pub fn new(step: f64) -> Option<Self> {
        if !valid_step(step) {
            return None;
        }
        power_filter(step).map(Self)
    }
    pub fn reset(&mut self) {
        self.0.reset();
    }
    pub fn filter(&mut self, u: f64) -> f64 {
        self.0.filter_checked(u)
    }
}

/// `ChRunningAverage`: mean and sample standard deviation of the most recent
/// `span` values. A reset discards all stored values and the standard
/// deviation covers only the values stored so far.
#[derive(Clone, Debug)]
pub struct RunningAverage {
    data: Vec<f64>,
    count: usize,
    std: f64,
}

impl RunningAverage {
    pub fn new(span: usize) -> Option<Self> {
        (span > 0).then(|| Self {
            data: vec![0.; span],
            count: 0,
            std: 0.,
        })
    }

    /// Insert a value and return the mean of the stored values.
    /// A nonfinite value returns NaN and is not stored.
    pub fn add(&mut self, value: f64) -> f64 {
        if !value.is_finite() {
            return f64::NAN;
        }
        let span = self.data.len();
        self.data[self.count % span] = value;
        self.count += 1;
        let size = self.count.min(span);
        let stored = &self.data[..size];
        let mean = self.data.iter().sum::<f64>() / size as f64;
        self.std = if size == 1 {
            0.
        } else {
            let sum: f64 = stored.iter().map(|v| (v - mean) * (v - mean)).sum();
            (sum / (size - 1) as f64).sqrt()
        };
        mean
    }

    /// Sample standard deviation of the stored values.
    pub fn std_dev(&self) -> f64 {
        self.std
    }

    pub fn reset(&mut self) {
        self.data.fill(0.);
        self.count = 0;
        self.std = 0.;
    }
}

/// `ChMovingAverage`: centered average over `2 n + 1` points. Near either end
/// the window shrinks symmetrically, so no sample reads outside the data.
pub fn moving_average(data: &[f64], half_span: usize) -> Option<Vec<f64>> {
    if !data.iter().all(|v| v.is_finite()) {
        return None;
    }
    let np = data.len();
    Some(
        (0..np)
            .map(|i| {
                let k = half_span.min(i).min(np - 1 - i);
                let mut sum = data[i];
                for j in 1..=k {
                    sum += data[i - j] + data[i + j];
                }
                sum / (2 * k + 1) as f64
            })
            .collect(),
    )
}

/// ChMotionFilter: the interface of ChMotionFilterSecondOrder and
/// ChMotionFilterThirdOrder.
pub trait MotionFilter {
    /// Reset: clears the filtered state and its history.
    fn reset(&mut self);
    /// GetFilteredPos of the last step.
    fn filtered_pos(&self) -> f64;
    /// GetFilteredVel of the last step.
    fn filtered_vel(&self) -> f64;
    /// GetFilteredAcc of the last step.
    fn filtered_acc(&self) -> f64;
}

macro_rules! motion {
    ($($t:ty),+) => {$(
        impl MotionFilter for $t {
            fn reset(&mut self) {
                <$t>::reset(self)
            }
            fn filtered_pos(&self) -> f64 {
                self.state.position
            }
            fn filtered_vel(&self) -> f64 {
                self.state.velocity
            }
            fn filtered_acc(&self) -> f64 {
                self.state.acceleration
            }
        }
    )+};
}

motion!(MotionFilterSecondOrder, MotionFilterThirdOrder);

/// Filtered position, velocity and acceleration of a motion filter.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotionState {
    pub position: f64,
    pub velocity: f64,
    pub acceleration: f64,
}

/// `ChMotionFilterSecondOrder`: constant-acceleration smoothing of a
/// setpoint under symmetric velocity and acceleration limits.
#[derive(Clone, Copy, Debug)]
pub struct MotionFilterSecondOrder {
    vmax: f64,
    amax: f64,
    step: f64,
    state: MotionState,
    velocity_old: f64,
}

impl MotionFilterSecondOrder {
    /// Limits and step must be positive and finite.
    pub fn new(vmax: f64, amax: f64, step: f64) -> Option<Self> {
        [vmax, amax, step]
            .into_iter()
            .all(|v| v.is_finite() && v > 0.)
            .then_some(Self {
                vmax,
                amax,
                step,
                state: MotionState::default(),
                velocity_old: 0.,
            })
    }

    pub fn state(&self) -> MotionState {
        self.state
    }

    /// Clear position, velocity, acceleration and the trapezoid history.
    pub fn reset(&mut self) {
        self.state = MotionState::default();
        self.velocity_old = 0.;
    }

    /// Return the filtered position. A nonfinite setpoint or result leaves the
    /// state unchanged and returns None.
    pub fn filter(&mut self, raw_pos: f64, raw_vel: f64) -> Option<f64> {
        if !(raw_pos.is_finite() && raw_vel.is_finite()) {
            return None;
        }
        let (amax, ts) = (self.amax, self.step);
        let err_pos = (self.state.position - raw_pos) / amax;
        let err_vel = (self.state.velocity - raw_vel) / amax;
        let z = 1. / ts * (err_pos / ts + err_vel / 2.);
        let z_dt = err_vel / ts;
        let m = ((1. + (1. + 8. * z.abs()).sqrt()) / 2.).floor();
        let sigma = z_dt + z / m + (m - 1.) / 2. * sign(z);
        let u = -amax
            * sigma.clamp(-1., 1.)
            * (1. + sign(self.state.velocity * sign(sigma) + self.vmax - ts * amax))
            / 2.;
        let velocity = self.state.velocity + ts * u;
        let position = self.state.position + ts / 2. * (velocity + self.velocity_old);
        if !(u.is_finite() && velocity.is_finite() && position.is_finite()) {
            return None;
        }
        self.state = MotionState {
            position,
            velocity,
            acceleration: u,
        };
        self.velocity_old = velocity;
        Some(position)
    }
}

/// `ChMotionFilterThirdOrder`: constant-jerk (double-S) smoothing under
/// symmetric velocity, acceleration and jerk limits.
#[derive(Clone, Copy, Debug)]
pub struct MotionFilterThirdOrder {
    vmax: f64,
    amax: f64,
    jmax: f64,
    step: f64,
    state: MotionState,
    jerk: f64,
    velocity_old: f64,
    acceleration_old: f64,
}

impl MotionFilterThirdOrder {
    pub fn new(vmax: f64, amax: f64, jmax: f64, step: f64) -> Option<Self> {
        [vmax, amax, jmax, step]
            .into_iter()
            .all(|v| v.is_finite() && v > 0.)
            .then_some(Self {
                vmax,
                amax,
                jmax,
                step,
                state: MotionState::default(),
                jerk: 0.,
                velocity_old: 0.,
                acceleration_old: 0.,
            })
    }

    pub fn state(&self) -> MotionState {
        self.state
    }

    pub fn jerk(&self) -> f64 {
        self.jerk
    }

    /// Clear the filtered state, the jerk and the trapezoid history.
    pub fn reset(&mut self) {
        let (vmax, amax, jmax, step) = (self.vmax, self.amax, self.jmax, self.step);
        *self = Self::new(vmax, amax, jmax, step).expect("validated limits");
    }

    /// Return the filtered position. A nonfinite setpoint or result, such as
    /// a raw acceleration equal to the limit, leaves the state unchanged and
    /// returns None.
    pub fn filter(&mut self, raw_pos: f64, raw_vel: f64, raw_acc: f64) -> Option<f64> {
        if !(raw_pos.is_finite() && raw_vel.is_finite() && raw_acc.is_finite()) {
            return None;
        }
        let (jmax, ts) = (self.jmax, self.step);
        let err_pos = (self.state.position - raw_pos) / jmax;
        let err_vel = (self.state.velocity - raw_vel) / jmax;
        let err_acc = (self.state.acceleration - raw_acc) / jmax;
        let errmax_vel = (self.vmax - raw_vel) / jmax;
        let errmax_acc = (self.amax - raw_acc) / jmax;
        let errmin_vel = (-self.vmax - raw_vel) / jmax;
        let errmin_acc = (-self.amax - raw_acc) / jmax;

        let delta = err_vel + (err_acc * err_acc.abs()) / 2.;
        let sign_delta = sign(delta);
        let sigma = err_pos + err_vel * err_acc * sign_delta
            - err_acc.powf(3.) / 6. * (1. - 3. * sign_delta.abs())
            + sign_delta / 4.
                * (2. * (err_acc * err_acc + 2. * err_vel * sign_delta).powf(3.)).sqrt();
        let ni_p = err_pos
            - errmax_acc * (err_acc * err_acc - 2. * err_vel) / 4.
            - (err_acc * err_acc - 2. * err_vel).powf(2.) / (8. * errmax_acc)
            - err_acc * (3. * err_vel - err_acc * err_acc) * (1. / 3.);
        let ni_m = err_pos
            - errmin_acc * (err_acc * err_acc + 2. * err_vel) / 4.
            - (err_acc * err_acc + 2. * err_vel).powf(2.) / (8. * errmin_acc)
            + err_acc * (3. * err_vel + err_acc * err_acc) * (1. / 3.);
        let mut s = sigma;
        if err_acc <= errmax_acc && err_vel <= err_acc * err_acc / 2. - errmax_acc * errmax_acc {
            s = ni_p;
        } else if err_acc >= errmin_acc
            && err_vel >= errmin_acc * errmin_acc - err_acc * err_acc / 2.
        {
            s = ni_m;
        }
        let uc =
            -jmax * sign(s + (1. - sign(s).abs()) * (delta + (1. - sign_delta.abs()) * err_acc));

        let coeff_ua = |a: f64| -jmax * sign(err_acc - a);
        let coeff_ucv = |v: f64| {
            let dv = err_acc * err_acc.abs() + 2. * (err_vel - v);
            -jmax * sign(dv + (1. - sign(dv).abs()) * err_acc)
        };
        let coeff_uv = |v: f64| coeff_ua(errmin_acc).max(coeff_ucv(v).min(coeff_ua(errmax_acc)));
        let u = coeff_uv(errmin_vel).max(uc.min(coeff_uv(errmax_vel)));

        let acceleration = self.state.acceleration + ts * u;
        let velocity = self.state.velocity + ts / 2. * (acceleration + self.acceleration_old);
        let position = self.state.position + ts / 2. * (velocity + self.velocity_old);
        if !(u.is_finite()
            && acceleration.is_finite()
            && velocity.is_finite()
            && position.is_finite())
        {
            return None;
        }
        self.jerk = u;
        self.state = MotionState {
            position,
            velocity,
            acceleration,
        };
        self.velocity_old = velocity;
        self.acceleration_old = acceleration;
        Some(position)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analogue_filters_match_difference_equations() {
        let mut i = IntegralFilter::new(0.5, 2.).unwrap();
        assert_eq!(i.filter(4.), 0.5);
        assert_eq!(i.filter(0.), 1.);
        let mut d = DerivativeFilter::new(0.5, 3.).unwrap();
        assert_eq!(d.filter(1.), 6.);
        assert_eq!(d.filter(1.), 0.);
        let mut lag = Pt1Filter::new(0.1, 0.4, 2.).unwrap();
        assert!((lag.filter(1.) - 0.4).abs() < 1e-15);
        let mut pd = Pd1Filter::new(0.1, 0.2, 3.).unwrap();
        assert!((pd.filter(1.) - 9.).abs() < 1e-14);
        assert!((pd.filter(1.) - 3.).abs() < 1e-14);
        let mut pdt = Pdt1Filter::new(0.1, 0.3, 0.15, 0.4).unwrap();
        // PD stage 1 + 3 = 4, then 0.4 * 4 * 0.1 / 0.25
        assert!((pdt.filter(1.) - 0.64).abs() < 1e-14);
        pdt.reset();
        assert!((pdt.filter(1.) - 0.64).abs() < 1e-14);
    }

    #[test]
    fn invalid_configuration_and_input_are_rejected() {
        assert!(IntegralFilter::new(0., 1.).is_none());
        assert!(IntegralFilter::new(0.1, 0.).is_none());
        assert!(Pt1Filter::new(0.1, -0.1, 1.).is_none());
        assert!(Butterworth::new(Response::Lowpass, 2, 0.01, -1.).is_none());
        assert!(RunningAverage::new(0).is_none());
        assert!(MotionFilterSecondOrder::new(1., 0., 0.01).is_none());
        let mut lag = Pt1Filter::new(0.1, 0.4, 1.).unwrap();
        let y = lag.filter(1.);
        assert!(lag.filter(f64::NAN).is_nan());
        assert!(lag.filter(f64::MAX * 1e10).is_nan());
        assert_eq!(lag.filter(1.), y + (1. - y) * 0.1 / 0.5);
    }

    #[test]
    fn butterworth_has_unit_dc_gain_and_pole_limits() {
        for poles in [0, 1, 2, 3, 4, 5, 6, 9] {
            let mut lp = Butterworth::new(Response::Lowpass, poles, 0.001, 20.).unwrap();
            let mut hp = Butterworth::new(Response::Highpass, poles, 0.001, 20.).unwrap();
            let (mut a, mut b) = (0., 0.);
            for _ in 0..20000 {
                a = lp.filter(1.);
                b = hp.filter(1.);
            }
            assert!((a - 1.).abs() < 1e-9 && b.abs() < 1e-9, "{poles}: {a} {b}");
        }
        // Corner attenuation of a 4-pole Butterworth is 1/sqrt(2).
        let mut lp = Butterworth::new(Response::Lowpass, 4, 1e-4, 10.).unwrap();
        let mut peak = 0.0_f64;
        for i in 0..200_000 {
            let y = lp.filter((TAU * 10. * f64::from(i) * 1e-4).sin());
            if i > 100_000 {
                peak = peak.max(y.abs());
            }
        }
        assert!((peak - 0.5_f64.sqrt()).abs() < 5e-3, "{peak}");
    }

    #[test]
    fn running_average_uses_only_stored_values_and_reset_clears_them() {
        let mut avg = RunningAverage::new(3).unwrap();
        assert_eq!(avg.add(2.), 2.);
        assert_eq!(avg.std_dev(), 0.);
        assert_eq!(avg.add(4.), 3.);
        assert!((avg.std_dev() - 2_f64.sqrt()).abs() < 1e-15);
        assert_eq!(avg.add(6.), 4.);
        assert_eq!(avg.std_dev(), 2.);
        assert_eq!(avg.add(8.), 6.);
        avg.reset();
        assert_eq!(avg.add(5.), 5.);
        assert_eq!(avg.std_dev(), 0.);
        assert_eq!(avg.add(7.), 6.);
    }

    #[test]
    fn moving_average_window_shrinks_at_both_ends() {
        let out = moving_average(&[1., 2., 3., 4., 5., 6., 7.], 2).unwrap();
        assert_eq!(out, [1., 2., 3., 4., 5., 6., 7.]);
        let out = moving_average(&[0., 0., 9., 0., 0.], 10).unwrap();
        assert_eq!(out, [0., 3., 9. / 5., 3., 0.]);
        assert_eq!(moving_average(&[], 3).unwrap(), Vec::<f64>::new());
        assert!(moving_average(&[1., f64::NAN], 1).is_none());
    }

    #[test]
    fn motion_filters_reach_a_step_without_exceeding_limits() {
        let mut second = MotionFilterSecondOrder::new(2., 4., 0.001).unwrap();
        let mut third = MotionFilterThirdOrder::new(2., 4., 20., 0.001).unwrap();
        let (mut vmax, mut amax) = (0.0_f64, 0.0_f64);
        for _ in 0..4000 {
            second.filter(1., 0.).unwrap();
            third.filter(1., 0., 0.).unwrap();
            vmax = vmax.max(second.state().velocity.abs());
            amax = amax.max(second.state().acceleration.abs());
            assert!(third.state().acceleration.abs() <= 4. + 1e-9);
        }
        assert!(vmax <= 2. + 1e-9 && amax <= 4. + 1e-12);
        assert!((second.state().position - 1.).abs() < 1e-3);
        assert!((third.state().position - 1.).abs() < 1e-2);
        second.reset();
        third.reset();
        assert_eq!(second.state(), MotionState::default());
        assert_eq!(third.state(), MotionState::default());
        assert!(third.filter(f64::NAN, 0., 0.).is_none());
        assert_eq!(third.state(), MotionState::default());
    }
}
