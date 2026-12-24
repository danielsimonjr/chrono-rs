//! Evaluate explicit stages with a caller-supplied acceleration model.
//! Replay only arithmetic from previously supplied samples. No Wasm imports
//! or persistent callback references are needed.
use super::geometry::{DATA, INPUT};
use crate::{
    linear::LinearError,
    timestepper::{ConstraintPenalty, ExplicitMethod, ExplicitStepper, State},
};

const CAPACITY: usize = 128;

#[no_mangle]
pub extern "C" fn explicit_stage(
    method: usize,
    n: usize,
    time: f64,
    dt: f64,
    samples: usize,
) -> usize {
    if !(1..=CAPACITY).contains(&n) || samples > 4 {
        return 0;
    }
    INPUT
        .with_borrow(|bytes| {
            let (words, tail) = bytes.as_chunks::<8>();
            if !tail.is_empty() || words.len() != 3 + 3 * n + (n + 1) * samples {
                return None;
            }
            let read = |i: usize| f64::from_le_bytes(words[i]);
            let vector = |start: usize| {
                let mut a = [0.; CAPACITY];
                for (i, v) in a[..n].iter_mut().enumerate() {
                    *v = read(start + i);
                }
                a
            };
            let penalty = match (read(0), read(1), read(2)) {
                (-1., 0., 0.) => None,
                (stiffness, damping, error) => Some(ConstraintPenalty {
                    stiffness,
                    damping,
                    error,
                }),
            };
            let mut stepper = ExplicitStepper {
                method: *ExplicitMethod::ALL.get(method)?,
                penalty,
            };
            let state = State {
                position: vector(3),
                velocity: vector(3 + n),
                acceleration: vector(3 + 2 * n),
            };
            let mut pending = None;
            let mut count = 0;
            let next = stepper.step(time, state, dt, |t, x, v, p| {
                if count == samples {
                    pending = Some((t, x, v, p.map_or(0., |c| c.error)));
                    return Err(LinearError::NoConvergence);
                }
                let start = 3 + 3 * n + count * (n + 1);
                count += 1;
                if let Some(p) = p {
                    p.error = read(start);
                } else if read(start) != 0. {
                    return Err(LinearError::InvalidInput);
                }
                Ok(vector(start + 1))
            });
            if count != samples {
                return None;
            }
            DATA.with_borrow_mut(|out| {
                out.clear();
                if let Some((t, x, v, error)) = pending {
                    out.extend([0., t, error]);
                    out.extend_from_slice(&x[..n]);
                    out.extend_from_slice(&v[..n]);
                } else {
                    let next = next.ok()?;
                    out.extend([1., time + dt, stepper.lumping_error()]);
                    out.extend_from_slice(&next.position[..n]);
                    out.extend_from_slice(&next.velocity[..n]);
                    out.extend_from_slice(&next.acceleration[..n]);
                }
                Some(out.len())
            })
        })
        .unwrap_or(0)
}
