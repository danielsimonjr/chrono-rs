//! ChCheckpointASCII::SYSTEM for the planar slider with ground and moving
//! support. Their two inactive rotations and derivatives are constant. The
//! two active bodies contribute 14 positions, 12 velocities and 12 accelerations.
use super::{factor_rows, LinearError, Model, QuaternionRate, SliderAssembly, State, StepControl};
use crate::{
    chrono_checkpoint::fields,
    math::{Quat, Vec3},
};
use std::fmt::Write;

const HHT: f64 = 12.; // ChTimestepper::Type::HHT
const MAX_BYTES: usize = 8192;

fn quaternion(q: &[f64]) -> Quat {
    Quat::new(q[0], q[1], q[2], q[3])
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn components(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

fn rotation(state: &State<12, 10>, start: usize) -> Option<QuaternionRate> {
    QuaternionRate::from_local(
        Quat::from_axis_angle(Vec3::Z, state.position[start + 5]),
        vector(&state.velocity[start + 3..]),
        vector(&state.acceleration[start + 3..]),
    )
}

fn read_rotation(
    q: &[f64],
    derivatives: &[f64],
    state: &State<12, 10>,
    start: usize,
) -> Option<QuaternionRate> {
    let q = quaternion(q);
    let rate = QuaternionRate::from_derivatives(
        q,
        quaternion(derivatives),
        quaternion(&derivatives[4..]),
    )?;
    let (v, a) = rate.local();
    let velocity = vector(&state.velocity[start + 3..]);
    let acceleration = vector(&state.acceleration[start + 3..]);
    // Internal quaternion derivatives refine, and must agree with, both
    // corresponding active angular state vectors.
    let tol = 1e-10;
    if q.x.abs() > tol
        || q.y.abs() > tol
        || (start == 0 && q.z.abs() > tol)
        || (v - velocity).norm() > tol * v.norm().max(1.)
        || (a - acceleration).norm() > tol * a.norm().max(1.)
        || [
            v.x,
            v.y,
            a.x,
            a.y,
            state.position[start + 2],
            state.velocity[start + 2],
            state.acceleration[start + 2],
        ]
        .iter()
        .any(|x| x.abs() > tol)
        || (start == 0 && (v.z.abs() > tol || a.z.abs() > tol))
    {
        return None;
    }
    Some(rate)
}

// Parse into fixed arrays. No input length, count, block tag or index can
// cause allocation or determine a loop bound.
fn read(text: &str, control: &mut StepControl) -> Option<(State<12, 10>, [QuaternionRate; 2])> {
    if text.len() > MAX_BYTES || !text.is_ascii() {
        return None;
    }
    let mut lines = text.lines();
    if lines.next()?.trim() != "SYSTEM" {
        return None;
    }
    let [time] = fields::<1>(lines.next()?)?;
    if time < 0. || !lines.next()?.split_ascii_whitespace().eq(["14", "12"]) {
        return None;
    }
    let mut x = [0.; 14];
    let mut velocity = [0.; 12];
    for v in x.iter_mut().chain(&mut velocity) {
        [*v] = fields::<1>(lines.next()?)?;
    }
    let data = fields::<73>(lines.next()?)?;
    // 12x1 acceleration; four indexed blocks of 8 quaternion derivatives;
    // 10x1 constraint reactions; tagged, two-entry timestepper block.
    if data[..3] != [72., 12., 1.]
        || data[15..17] != [41., 4.]
        || data[57..59] != [10., 1.]
        || data[69..71] != [HHT, 2.]
        || lines.any(|line| !line.trim().is_empty())
    {
        return None;
    }
    for (id, body) in data[17..57].as_chunks::<10>().0.iter().enumerate() {
        if body[..2] != [id as f64, 8.] || ((id == 0 || id == 3) && body[2..] != [0.; 8]) {
            return None;
        }
    }
    control.load_internal_state(&data[71..]).ok()?;
    let mut state = State {
        time,
        position: [0.; 12],
        velocity,
        acceleration: data[3..15].try_into().ok()?,
        multipliers: data[59..69].try_into().ok()?,
    };
    state.position[..3].copy_from_slice(&x[..3]);
    state.position[6..9].copy_from_slice(&x[7..10]);
    let cart = read_rotation(&x[3..7], &data[29..37], &state, 0)?;
    let bob = read_rotation(&x[10..14], &data[39..47], &state, 6)?;
    // Canonical angle for equivalent signs. A saved quaternion carries no
    // revolution counter.
    let q = bob.rotation();
    state.position[11] = 2.
        * if q.w < 0. {
            (-q.z).atan2(-q.w)
        } else {
            q.z.atan2(q.w)
        };
    Some((state, [cart, bob]))
}

impl SliderAssembly {
    /// Write a current-format Chrono SYSTEM checkpoint for the ground, cart,
    /// bob and fixed support, in that order. As in C++, model parameters,
    /// joint choice, solver options and work counters are not serialized.
    pub fn save_checkpoint(&self, control: &StepControl) -> Result<String, LinearError> {
        let [h, streak] = control.save_internal_state()?;
        let s = &self.state;
        let rotations = match self.restored_rotations {
            Some(q) => q,
            None => [
                rotation(s, 0).ok_or(LinearError::NumericalBreakdown)?,
                rotation(s, 6).ok_or(LinearError::NumericalBreakdown)?,
            ],
        };
        let mut text = format!("SYSTEM\n{:e}\n14 12\n", s.time);
        for (start, rate) in [0, 6].into_iter().zip(rotations) {
            for x in &s.position[start..start + 3] {
                writeln!(text, "{x:e}").unwrap();
            }
            for x in components(rate.rotation()) {
                writeln!(text, "{x:e}").unwrap();
            }
        }
        for x in s.velocity {
            writeln!(text, "{x:e}").unwrap();
        }
        text.push_str("72 12 1");
        for x in s.acceleration {
            write!(text, " {x:e}").unwrap();
        }
        text.push_str(" 41 4 0 8 0 0 0 0 0 0 0 0");
        for (i, rate) in rotations.into_iter().enumerate() {
            write!(text, " {} 8", i + 1).unwrap();
            for x in components(rate.dt())
                .into_iter()
                .chain(components(rate.dt2()))
            {
                write!(text, " {x:e}").unwrap();
            }
        }
        text.push_str(" 3 8 0 0 0 0 0 0 0 0 10 1");
        for x in s.multipliers {
            write!(text, " {x:e}").unwrap();
        }
        writeln!(text, " {HHT} 2 {h:e} {streak}").unwrap();
        Ok(text)
    }

    /// Restore a current-format SYSTEM checkpoint into the matching slider.
    /// The pendulum angle is recovered modulo 2π. This operation leaves the
    /// model, Jacobian policy and counters unchanged. Invalid inputs have no effect.
    pub fn load_checkpoint(
        &mut self,
        text: &str,
        control: &mut StepControl,
    ) -> Result<(), LinearError> {
        let mut next = *control;
        let (state, rotations) = read(text, &mut next).ok_or(LinearError::InvalidInput)?;
        let rows = self.model.constraints(state.time, &state.position);
        factor_rows(&rows)?;
        if rows.iter().any(|r| !r.value.is_finite())
            || !state
                .net_force(&self.model, &rows)
                .iter()
                .all(|x| x.is_finite())
        {
            return Err(LinearError::InvalidInput);
        }
        self.force_setup();
        self.state = state;
        self.restored_rotations = Some(rotations);
        *control = next;
        Ok(())
    }
}
