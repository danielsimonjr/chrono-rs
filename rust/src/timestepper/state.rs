//! Checked ChState and ChStateDelta operations for additive coordinates and
//! rigid-body blocks. A layout supplies the integrable's increment rule.
use crate::{
    linear::LinearError::{self, InvalidInput, NumericalBreakdown},
    math::{Quat, Vec3},
    rotation_spline::{from_rot_vec_with, rot_vec},
};

const MAX_VELOCITIES: usize = 1 << 20;
const MAX_VALUES: usize = MAX_VELOCITIES * 2 + MAX_VELOCITIES / 6;

fn validate(values: &[f64]) -> Result<(), LinearError> {
    if values.len() > MAX_VALUES || !values.iter().all(|x| x.is_finite()) {
        Err(InvalidInput)
    } else {
        Ok(())
    }
}

fn checked(values: Vec<f64>) -> Result<Vec<f64>, LinearError> {
    if values.iter().all(|x| x.is_finite()) {
        Ok(values)
    } else {
        Err(NumericalBreakdown)
    }
}

/// Body offsets refer to velocity space. Each block uses world translation
/// followed by local angular velocity, and XYZ followed by WXYZ in x.
/// All other coordinates, including shafts, are additive.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StateLayout {
    nv: usize,
    bodies: Vec<usize>,
}

impl StateLayout {
    /// Offsets must be sorted and disjoint. Up to 2^20 velocity coordinates.
    pub fn new(velocity_size: usize, body_offsets: &[usize]) -> Result<Self, LinearError> {
        if velocity_size > MAX_VELOCITIES || body_offsets.len() > velocity_size / 6 {
            return Err(InvalidInput);
        }
        let mut end = 0;
        for &offset in body_offsets {
            if offset < end || offset > velocity_size - 6 {
                return Err(InvalidInput);
            }
            end = offset + 6;
        }
        Ok(Self {
            nv: velocity_size,
            bodies: body_offsets.to_vec(),
        })
    }

    pub fn position_size(&self) -> usize {
        self.nv + self.bodies.len()
    }

    pub fn velocity_size(&self) -> usize {
        self.nv
    }

    /// Allocate x, v and a at their respective widths. As for setZero, an
    /// all-zero quaternion is storage awaiting initialization.
    pub fn setup(&self) -> (StateVector<'_>, StateDelta<'_>, StateDelta<'_>) {
        let x = StateVector::zeros(self.position_size(), Some(self));
        let v = StateDelta::zeros(self.nv, Some(self));
        (x, v.clone(), v)
    }

    /// First-order view, packing `y = [x,v]` with tangent `dy = [dx,dv]`.
    pub fn setup_packed(&self) -> (StateVector<'_>, StateDelta<'_>) {
        (
            StateVector::zeros(self.position_size() + self.nv, Some(self)),
            StateDelta::zeros(self.nv * 2, Some(self)),
        )
    }

    pub fn pack(&self, x: &[f64], v: &[f64]) -> Result<StateVector<'_>, LinearError> {
        if x.len() != self.position_size() || v.len() != self.nv {
            return Err(InvalidInput);
        }
        validate(x)?;
        validate(v)?;
        Ok(StateVector {
            values: [x, v].concat(),
            layout: Some(self),
        })
    }

    pub fn split<'a>(&self, y: &'a [f64]) -> Result<(&'a [f64], &'a [f64]), LinearError> {
        if y.len() != self.position_size() + self.nv {
            return Err(InvalidInput);
        }
        validate(y)?;
        Ok(y.split_at(self.position_size()))
    }

    fn tangent_size(&self, size: usize) -> Result<usize, LinearError> {
        if size == self.position_size() {
            Ok(self.nv)
        } else if size == self.position_size() + self.nv {
            Ok(2 * self.nv)
        } else {
            Err(InvalidInput)
        }
    }

    /// Advance x alone or the packed state. Quaternion increments multiply on
    /// the right, with no sign canonicalization or implicit renormalization.
    pub fn increment(&self, state: &[f64], delta: &[f64]) -> Result<Vec<f64>, LinearError> {
        self.increment_with(state, delta, f64::sin_cos)
    }

    pub(crate) fn increment_with(
        &self,
        state: &[f64],
        delta: &[f64],
        sin_cos: fn(f64) -> (f64, f64),
    ) -> Result<Vec<f64>, LinearError> {
        if delta.len() != self.tangent_size(state.len())? {
            return Err(InvalidInput);
        }
        validate(state)?;
        validate(delta)?;
        let mut out = Vec::with_capacity(state.len());
        let mut start = 0;
        for (i, &offset) in self.bodies.iter().enumerate() {
            let end = offset + 3;
            out.extend((start..end).map(|j| state[j + i] + delta[j]));
            let angle = Vec3::new(delta[end], delta[end + 1], delta[end + 2]);
            let q = quat(state, end + i) * from_rot_vec_with(angle, sin_cos);
            out.extend([q.w, q.x, q.y, q.z]);
            start = end + 3;
        }
        out.extend((start..delta.len()).map(|j| state[j + self.bodies.len()] + delta[j]));
        checked(out)
    }

    /// ChBody::IntStateGetIncrement for the position blocks, with a direct
    /// difference of any packed velocity tail. Signed paths can exceed pi.
    pub fn get_increment(&self, next: &[f64], state: &[f64]) -> Result<Vec<f64>, LinearError> {
        let size = self.tangent_size(state.len())?;
        if next.len() != state.len() {
            return Err(InvalidInput);
        }
        validate(next)?;
        validate(state)?;
        let mut out = Vec::with_capacity(size);
        let mut start = 0;
        for (i, &offset) in self.bodies.iter().enumerate() {
            let end = offset + 3;
            out.extend((start..end).map(|j| next[j + i] - state[j + i]));
            let relative = quat(state, end + i).conjugate() * quat(next, end + i);
            if !relative.is_finite() || !relative.vector().norm_squared().is_finite() {
                return Err(NumericalBreakdown);
            }
            let angle = rot_vec(relative);
            out.extend([angle.x, angle.y, angle.z]);
            start = end + 3;
        }
        let shift = self.bodies.len();
        out.extend((start..size).map(|j| next[j + shift] - state[j + shift]));
        checked(out)
    }
}

fn quat(values: &[f64], i: usize) -> Quat {
    Quat::new(values[i], values[i + 1], values[i + 2], values[i + 3])
}

/// ChState and ChStateDelta share ordinary vector operations. Only ChState
/// uses the associated layout to apply a tangent increment.
#[derive(Clone, Debug, PartialEq)]
pub struct StateValues<'a, const DELTA: bool> {
    values: Vec<f64>,
    layout: Option<&'a StateLayout>,
}

pub type StateVector<'a> = StateValues<'a, false>;
pub type StateDelta<'a> = StateValues<'a, true>;

impl<const DELTA: bool> Default for StateValues<'_, DELTA> {
    fn default() -> Self {
        Self::zeros(1, None)
    }
}

impl<'a, const DELTA: bool> StateValues<'a, DELTA> {
    fn zeros(size: usize, layout: Option<&'a StateLayout>) -> Self {
        Self {
            values: vec![0.; size],
            layout,
        }
    }

    pub fn zeroed(size: usize, layout: Option<&'a StateLayout>) -> Result<Self, LinearError> {
        if size > MAX_VALUES {
            return Err(InvalidInput);
        }
        Ok(Self::zeros(size, layout))
    }

    pub fn new(values: &[f64], layout: Option<&'a StateLayout>) -> Result<Self, LinearError> {
        validate(values)?;
        Ok(Self {
            values: values.to_vec(),
            layout,
        })
    }

    pub fn values(&self) -> &[f64] {
        &self.values
    }

    pub fn into_values(self) -> Vec<f64> {
        self.values
    }

    pub fn integrable(&self) -> Option<&'a StateLayout> {
        self.layout
    }

    pub fn set_zero(
        &mut self,
        size: usize,
        layout: Option<&'a StateLayout>,
    ) -> Result<(), LinearError> {
        *self = Self::zeroed(size, layout)?;
        Ok(())
    }

    pub fn assign(&mut self, values: &[f64]) -> Result<(), LinearError> {
        *self = Self::new(values, self.layout)?;
        Ok(())
    }

    fn apply(&self, values: impl Iterator<Item = f64>) -> Result<Self, LinearError> {
        Ok(Self {
            values: checked(values.collect())?,
            layout: self.layout,
        })
    }

    fn combine(&self, rhs: &[f64], sign: f64) -> Result<Self, LinearError> {
        if rhs.len() != self.values.len() {
            return Err(InvalidInput);
        }
        validate(rhs)?;
        self.apply(self.values.iter().zip(rhs).map(|(&a, &b)| a + sign * b))
    }

    /// Raw vector addition, including all four components of a quaternion.
    pub fn plus_vector(&self, rhs: &[f64]) -> Result<Self, LinearError> {
        self.combine(rhs, 1.)
    }

    pub fn minus_vector(&self, rhs: &[f64]) -> Result<Self, LinearError> {
        self.combine(rhs, -1.)
    }

    pub fn scaled(&self, factor: f64) -> Result<Self, LinearError> {
        if !factor.is_finite() {
            return Err(InvalidInput);
        }
        self.apply(self.values.iter().map(|x| x * factor))
    }
}

impl StateDelta<'_> {
    pub fn scale_assign(&mut self, factor: f64) -> Result<(), LinearError> {
        *self = self.scaled(factor)?;
        Ok(())
    }
}

impl StateVector<'_> {
    pub fn increment(&self, delta: &StateDelta<'_>) -> Result<Self, LinearError> {
        let values = self
            .layout
            .ok_or(InvalidInput)?
            .increment(self.values(), delta.values())?;
        Ok(Self {
            values,
            layout: self.layout,
        })
    }

    pub fn decrement(&self, delta: &StateDelta<'_>) -> Result<Self, LinearError> {
        self.increment(&delta.scaled(-1.)?)
    }

    pub fn increment_assign(&mut self, delta: &StateDelta<'_>) -> Result<(), LinearError> {
        *self = self.increment(delta)?;
        Ok(())
    }

    pub fn decrement_assign(&mut self, delta: &StateDelta<'_>) -> Result<(), LinearError> {
        *self = self.decrement(delta)?;
        Ok(())
    }
}

impl<'a> std::ops::Add<&StateDelta<'_>> for &StateVector<'a> {
    type Output = Result<StateVector<'a>, LinearError>;

    fn add(self, rhs: &StateDelta<'_>) -> Self::Output {
        self.increment(rhs)
    }
}

impl<'a> std::ops::Sub<&StateDelta<'_>> for &StateVector<'a> {
    type Output = Result<StateVector<'a>, LinearError>;

    fn sub(self, rhs: &StateDelta<'_>) -> Self::Output {
        self.decrement(rhs)
    }
}

impl<'a> std::ops::Add<&StateVector<'a>> for &StateDelta<'_> {
    type Output = Result<StateVector<'a>, LinearError>;

    fn add(self, rhs: &StateVector<'a>) -> Self::Output {
        rhs.increment(self)
    }
}

impl<'a> std::ops::Sub<&StateVector<'a>> for &StateDelta<'_> {
    type Output = Result<StateVector<'a>, LinearError>;

    fn sub(self, rhs: &StateVector<'a>) -> Self::Output {
        // In ChIntegrable.h, Dy - y also means y advanced by -Dy.
        rhs.decrement(self)
    }
}

impl<const DELTA: bool> std::ops::Neg for StateValues<'_, DELTA> {
    type Output = Self;

    fn neg(mut self) -> Self::Output {
        for x in &mut self.values {
            *x = -*x;
        }
        self
    }
}
