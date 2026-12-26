//! The forward differences of the stiff links ChLinkTSDA and ChLinkRSDA (`ComputeJacobians`).
use crate::{
    joints::LockBodyState,
    math::{Quat, Vec3},
};

/// The perturbation of the forward differences (`m_FD_delta` of both classes).
pub(super) const DELTA: f64 = 1e-8;

/// The Jacobians of a stiff link: square matrices of `12 + states` rows, row by row.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Jacobians {
    pub k: Vec<f64>,
    pub r: Vec<f64>,
}

impl Jacobians {
    /// From the generalized force `q` and those at the states of [perturbed] after the first: 12 columns of `K`, then
    /// the columns of `R`. None for a value that is not finite.
    pub fn new(q: &[f64], moved: &[Vec<f64>]) -> Option<Self> {
        let size = q.len();
        let (mut k, mut r) = (vec![0.; size * size], vec![0.; size * size]);
        for (i, moved) in moved.iter().enumerate() {
            let (matrix, column) = if i < 12 {
                (&mut k, i)
            } else {
                (&mut r, i - 12)
            };
            for row in 0..size {
                matrix[row * size + column] = (moved[row] - q[row]) * (1. / DELTA);
            }
        }
        k.iter()
            .chain(&r)
            .all(|v| v.is_finite())
            .then_some(Self { k, r })
    }

    /// `LoadKRMMatrices`: `-(Kfactor K + Rfactor R)`.
    pub fn load_krm(&self, kfactor: f64, rfactor: f64) -> Vec<f64> {
        self.k
            .iter()
            .zip(&self.r)
            .map(|(k, r)| -kfactor * k - rfactor * r)
            .collect()
    }
}

/// The current state, then for a stiff link the states of `ComputeJacobians`: the 12 position coordinates of the bodies,
/// their 12 speeds, then the internal states, each moved by 1e-8. The speeds pass through one vector to which C++ adds
/// and from which it takes the increment, so later columns see the rounding of the earlier ones.
pub(super) fn perturbed(
    bodies: &[LockBodyState; 2],
    states: &[f64],
    stiff: bool,
) -> Option<Vec<([LockBodyState; 2], Vec<f64>)>> {
    let mut out = vec![(*bodies, states.to_vec())];
    if !stiff {
        return Some(out);
    }
    for i in 0..12 {
        let mut b = *bodies;
        let (body, part, axis) = (&mut b[i / 6], i / 3 % 2, i % 3);
        if part == 0 {
            body.position[axis] += DELTA;
        } else {
            let mut turn = Vec3::ZERO;
            turn[axis] = DELTA;
            body.rotation = body.rotation * Quat::from_rotation_vector(turn)?;
        }
        out.push((b, states.to_vec()));
    }
    let mut b = *bodies;
    for i in 0..12 {
        let part = |b: &mut [LockBodyState; 2], d: f64| {
            let body = &mut b[i / 6];
            let v = if i / 3 % 2 == 0 {
                &mut body.velocity
            } else {
                &mut body.angular_velocity
            };
            v[i % 3] += d;
        };
        part(&mut b, DELTA);
        out.push((b, states.to_vec()));
        part(&mut b, -DELTA);
    }
    let mut states = states.to_vec();
    for i in 0..states.len() {
        states[i] += DELTA;
        out.push((b, states.clone()));
        states[i] -= DELTA;
    }
    Some(out)
}
