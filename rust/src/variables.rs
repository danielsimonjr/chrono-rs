//! Variable blocks for Chrono solver descriptors: the ChVariables base and its kinds.
//!
//! Corresponds to `ChVariablesGeneric` and `ChVariablesGenericDiagonalMass` ([Variables::dense],
//! [Variables::diagonal]), `ChVariablesBodyOwnMass` ([Variables::body]), `ChVariablesBodySharedMass` with
//! `ChSharedMassBody` ([Variables::shared_body], [BodyMass]), `ChVariablesNode` ([Variables::node]) and
//! `ChVariablesShaft` ([Variables::shaft]). Each kind keeps the operation order of its C++ products.
//! The disabled flag is a descriptor filter. Individual block operations
//! still apply when disabled, just as in Chrono.
use crate::{linear::LinearError, sparsity::SparseMatrix, vehicle_json::Object};
use std::{
    borrow::Cow,
    sync::{Arc, Mutex},
};

/// A 3 × 3 matrix by rows.
pub type Matrix3 = [[f64; 3]; 3];
const IDENTITY: Matrix3 = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

/// ChSharedMassBody: the mass (kg) and inertia (kg m²) about the center of mass of a rigid body, with their inverses. Many
/// [Variables::shared_body] blocks can read one record through a [SharedBodyMass].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyMass {
    mass: f64,
    inv_mass: f64,
    inertia: Matrix3,
    inv_inertia: Matrix3,
}

impl Default for BodyMass {
    /// Unit mass and unit inertia, as the ChSharedMassBody constructor.
    fn default() -> Self {
        Self {
            mass: 1.,
            inv_mass: 1.,
            inertia: IDENTITY,
            inv_inertia: IDENTITY,
        }
    }
}

impl BodyMass {
    pub fn mass(&self) -> f64 {
        self.mass
    }
    /// The inverse mass: `1/mass` (ChSharedMassBody::inv_mass).
    pub fn inverse_mass(&self) -> f64 {
        self.inv_mass
    }
    pub fn inertia(&self) -> Matrix3 {
        self.inertia
    }
    /// The inverse inertia, by cofactors in the operation order of Eigen (ChSharedMassBody::inv_inertia).
    pub fn inverse_inertia(&self) -> Matrix3 {
        self.inv_inertia
    }
    /// ChSharedMassBody::SetBodyMass. A mass that is zero or not finite is refused with the record unchanged: C++ stores an
    /// infinite inverse mass there.
    pub fn set_mass(&mut self, mass: f64) -> Result<(), LinearError> {
        if !mass.is_finite() || mass == 0. {
            return Err(LinearError::InvalidInput);
        }
        self.mass = mass;
        self.inv_mass = 1. / mass;
        Ok(())
    }
    /// ChSharedMassBody::SetBodyInertia. A singular or nonfinite inertia is refused with the record unchanged.
    pub fn set_inertia(&mut self, inertia: Matrix3) -> Result<(), LinearError> {
        if !inertia.iter().flatten().all(|v| v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        self.inv_inertia =
            crate::field::stress::inverse(&inertia).ok_or(LinearError::InvalidInput)?;
        self.inertia = inertia;
        Ok(())
    }
    // The archive record of ChSharedMassBody: the mass only, as C++ writes it.
    fn record(&self, id: Option<u32>) -> Object {
        let mut record = Object::archive_components([]);
        archive_number(&mut record, "mass", self.mass);
        record.insert_integer("_version_N6chrono16ChSharedMassBodyE", 0);
        if let Some(id) = id {
            record.insert_integer("_object_ID", id);
        }
        record
    }
    /// The JSON archive of ChSharedMassBody::ArchiveOut under `name`: the version and the mass (C++ leaves the inertia
    /// out). Keys are sorted and the text is compact.
    pub fn archive_json(&self, name: &str) -> Option<String> {
        Object::archive_record([(name, self.record(None))]).to_archive()
    }
    /// ChSharedMassBody::ArchiveIn: read the mass of a record named `name`. The inertia stays.
    pub fn read_archive(&mut self, text: &str, name: &str) -> Result<(), LinearError> {
        let root = archive_root(text)?;
        let record = root
            .object(name)
            .filter(|_| root.only_keys(&[name]))
            .ok_or(LinearError::InvalidInput)?;
        let mass = read_body_mass(record, false)?;
        self.set_mass(mass)
    }
}

/// A number as the C++ JSON archive writes it: an integral value without a fraction.
pub(crate) fn archive_number(record: &mut Object, key: &str, value: f64) {
    if value.fract() == 0. && value.abs() < 2_147_483_648. {
        record.insert_signed(key, value as i32);
    } else {
        record.insert_number(key, value);
    }
}

pub(crate) fn archive_root(text: &str) -> Result<Object, LinearError> {
    if text.len() > 4096 {
        return Err(LinearError::InvalidInput);
    }
    Object::parse_archive(text).ok_or(LinearError::InvalidInput)
}

fn read_body_mass(record: &Object, object: bool) -> Result<f64, LinearError> {
    const VERSION: &str = "_version_N6chrono16ChSharedMassBodyE";
    let keys: &[&str] = if object {
        &[VERSION, "mass", "_object_ID"]
    } else {
        &[VERSION, "mass"]
    };
    if !record.only_keys(keys)
        || record.id(VERSION) != Some(0)
        || (object && record.id("_object_ID").is_none())
    {
        return Err(LinearError::InvalidInput);
    }
    record.number("mass").ok_or(LinearError::InvalidInput)
}

/// The shared record of ChVariablesBodySharedMass: blocks that hold clones of one handle read the same mass and inertia,
/// and an edit through [SharedBodyMass::set] reaches all of them, as an edit of the C++ ChSharedMassBody does. Two handles
/// compare equal when their records are equal.
#[derive(Clone, Debug, Default)]
pub struct SharedBodyMass(Arc<Mutex<BodyMass>>);

impl SharedBodyMass {
    pub fn new(record: BodyMass) -> Self {
        Self(Arc::new(Mutex::new(record)))
    }
    /// A copy of the shared record.
    pub fn get(&self) -> BodyMass {
        *self
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }
    /// Replace the shared record for every block that holds this handle.
    pub fn set(&self, record: BodyMass) {
        *self
            .0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) = record;
    }
    /// True when both handles refer to one record.
    pub fn same(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl PartialEq for SharedBodyMass {
    fn eq(&self, other: &Self) -> bool {
        self.same(other) || self.get() == other.get()
    }
}

/// The C++ class of a block and the data that its products read.
#[derive(Clone, Debug, PartialEq)]
enum Kind {
    /// ChVariablesGeneric or ChVariablesGenericDiagonalMass: `mass` and `inverse` hold the matrices.
    Generic,
    /// ChVariablesBodyOwnMass.
    OwnBody(BodyMass),
    /// ChVariablesBodySharedMass; None before SetSharedMass.
    SharedBody(Option<SharedBodyMass>),
    /// ChVariablesNode: the mass of a 3-DOF point (kg).
    Node(f64),
    /// ChVariablesShaft: inertia (kg m²), its inverse and the index of the shaft.
    Shaft {
        inertia: f64,
        inverse: f64,
        shaft: Option<usize>,
    },
}

/// A single variable's differential state, right-hand side and mass.
/// Dense matrices use row-major storage, diagonal blocks store only the diagonal.
#[derive(Clone, Debug, PartialEq)]
pub struct Variables {
    state: Vec<f64>,
    force: Vec<f64>,
    mass: Vec<f64>,
    // As in ChVariablesGeneric, this is separate user-provided storage.
    // A diagonal block instead divides by mass directly.
    inverse: Option<Vec<f64>>,
    offset: u32,
    disabled: bool,
    kind: Kind,
    // ChVariablesBody::user_data and ChVariablesNode::user_data, an opaque tag.
    user_data: Option<u64>,
}

fn validate(v: &[f64], len: usize) -> Result<(), LinearError> {
    if v.len() != len || v.iter().any(|x| !x.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    Ok(())
}

fn assign(dst: &mut [f64], src: &[f64]) -> Result<(), LinearError> {
    validate(src, dst.len())?;
    dst.copy_from_slice(src);
    Ok(())
}

fn checked(x: f64) -> Result<f64, LinearError> {
    x.is_finite()
        .then_some(x)
        .ok_or(LinearError::NumericalBreakdown)
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

impl Default for Variables {
    /// The ChVariables constructor: one degree of freedom with unit mass.
    fn default() -> Self {
        Self::dense(1).unwrap()
    }
}

/// Validate a body block of a kind and return its mass record.
fn body_record(kind: &Kind) -> Result<BodyMass, LinearError> {
    match kind {
        Kind::OwnBody(m) => Ok(*m),
        Kind::SharedBody(Some(shared)) => Ok(shared.get()),
        _ => Err(LinearError::InvalidInput),
    }
}

fn row_dot(row: &[f64; 3], x: &[f64]) -> f64 {
    row[0] * x[0] + row[1] * x[1] + row[2] * x[2]
}

impl Variables {
    /// Create a dense block with zero state and force and identity mass
    /// and inverse. Supports 1 to 1024 degrees of freedom.
    pub fn dense(dof: usize) -> Result<Self, LinearError> {
        if !(1..=1024).contains(&dof) {
            return Err(LinearError::InvalidInput);
        }
        let mut block = Self::diagonal(dof)?;
        let mut mass = vec![0.; dof * dof];
        for x in mass.iter_mut().step_by(dof + 1) {
            *x = 1.;
        }
        block.inverse = Some(mass.clone());
        block.mass = mass;
        Ok(block)
    }

    /// Create a diagonal block with unit masses and zero state and force.
    /// Supports 1 to 250,000 degrees of freedom.
    pub fn diagonal(dof: usize) -> Result<Self, LinearError> {
        if !(1..=250_000).contains(&dof) {
            return Err(LinearError::InvalidInput);
        }
        Ok(Self {
            state: vec![0.; dof],
            force: vec![0.; dof],
            mass: vec![1.; dof],
            inverse: None,
            offset: 0,
            disabled: false,
            kind: Kind::Generic,
            user_data: None,
        })
    }

    fn of_kind(dof: usize, kind: Kind) -> Self {
        Self {
            state: vec![0.; dof],
            force: vec![0.; dof],
            mass: Vec::new(),
            inverse: None,
            offset: 0,
            disabled: false,
            kind,
            user_data: None,
        }
    }

    /// ChVariablesBodyOwnMass: 6 degrees of freedom (3 speeds, 3 angular speeds) with unit mass and inertia.
    pub fn body() -> Self {
        Self::of_kind(6, Kind::OwnBody(BodyMass::default()))
    }

    /// ChVariablesBodySharedMass without its shared record: the products refuse to run until [Self::set_shared_mass].
    pub fn shared_body() -> Self {
        Self::of_kind(6, Kind::SharedBody(None))
    }

    /// ChVariablesNode: 3 degrees of freedom of a point with unit mass.
    pub fn node() -> Self {
        Self::of_kind(3, Kind::Node(1.))
    }

    /// ChVariablesShaft: one degree of freedom with unit inertia and no shaft.
    pub fn shaft() -> Self {
        Self::of_kind(
            1,
            Kind::Shaft {
                inertia: 1.,
                inverse: 1.,
                shaft: None,
            },
        )
    }

    /// The name of the C++ class of this block.
    pub fn class_name(&self) -> &'static str {
        match &self.kind {
            Kind::Generic if self.inverse.is_some() => "ChVariablesGeneric",
            Kind::Generic => "ChVariablesGenericDiagonalMass",
            Kind::OwnBody(_) => "ChVariablesBodyOwnMass",
            Kind::SharedBody(_) => "ChVariablesBodySharedMass",
            Kind::Node(_) => "ChVariablesNode",
            Kind::Shaft { .. } => "ChVariablesShaft",
        }
    }

    /// ChVariablesBody::GetBodyMass of an own or shared body block (kg); None for the other kinds and a shared block
    /// without its record.
    pub fn body_mass(&self) -> Option<f64> {
        body_record(&self.kind).ok().map(|m| m.mass)
    }
    /// ChVariablesBody::GetBodyInertia (kg m²).
    pub fn body_inertia(&self) -> Option<Matrix3> {
        body_record(&self.kind).ok().map(|m| m.inertia)
    }
    /// ChVariablesBody::GetBodyInvInertia.
    pub fn body_inverse_inertia(&self) -> Option<Matrix3> {
        body_record(&self.kind).ok().map(|m| m.inv_inertia)
    }
    /// ChVariablesBodyOwnMass::SetBodyMass. A zero mass gets the inverse mass 1e32, as in C++. Refused, with the block
    /// unchanged, for a mass that is not finite and for the other kinds (a shared block edits its [BodyMass]).
    pub fn set_body_mass(&mut self, mass: f64) -> Result<(), LinearError> {
        let Kind::OwnBody(m) = &mut self.kind else {
            return Err(LinearError::InvalidInput);
        };
        if !mass.is_finite() {
            return Err(LinearError::InvalidInput);
        }
        m.mass = mass;
        m.inv_mass = if mass != 0. { 1. / mass } else { 1e32 };
        Ok(())
    }
    /// ChVariablesBodyOwnMass::SetBodyInertia. A singular or nonfinite inertia is refused with the block unchanged.
    pub fn set_body_inertia(&mut self, inertia: Matrix3) -> Result<(), LinearError> {
        let Kind::OwnBody(m) = &mut self.kind else {
            return Err(LinearError::InvalidInput);
        };
        m.set_inertia(inertia)
    }
    /// ChVariablesBodySharedMass::GetSharedMass: a clone of the handle.
    pub fn shared_mass(&self) -> Option<SharedBodyMass> {
        match &self.kind {
            Kind::SharedBody(shared) => shared.clone(),
            _ => None,
        }
    }
    /// ChVariablesBodySharedMass::SetSharedMass. Refused for the other kinds.
    pub fn set_shared_mass(&mut self, shared: SharedBodyMass) -> Result<(), LinearError> {
        let Kind::SharedBody(slot) = &mut self.kind else {
            return Err(LinearError::InvalidInput);
        };
        *slot = Some(shared);
        Ok(())
    }
    /// ChVariablesNode::GetNodeMass (kg).
    pub fn node_mass(&self) -> Option<f64> {
        match self.kind {
            Kind::Node(m) => Some(m),
            _ => None,
        }
    }
    /// ChVariablesNode::SetNodeMass; the inverse is formed in each product, as in C++. Refused for a mass that is not
    /// finite and for the other kinds.
    pub fn set_node_mass(&mut self, mass: f64) -> Result<(), LinearError> {
        match &mut self.kind {
            Kind::Node(m) if mass.is_finite() => {
                *m = mass;
                Ok(())
            }
            _ => Err(LinearError::InvalidInput),
        }
    }
    /// ChVariablesShaft::GetInertia (kg m²).
    pub fn shaft_inertia(&self) -> Option<f64> {
        match self.kind {
            Kind::Shaft { inertia, .. } => Some(inertia),
            _ => None,
        }
    }
    /// ChVariablesShaft::GetInvInertia.
    pub fn shaft_inverse_inertia(&self) -> Option<f64> {
        match self.kind {
            Kind::Shaft { inverse, .. } => Some(inverse),
            _ => None,
        }
    }
    /// ChVariablesShaft::SetInertia: the inertia and its inverse `1/inertia`. Refused for an inertia that is zero or not
    /// finite (C++ stores an infinite inverse) and for the other kinds.
    pub fn set_shaft_inertia(&mut self, value: f64) -> Result<(), LinearError> {
        match &mut self.kind {
            Kind::Shaft {
                inertia, inverse, ..
            } if value.is_finite() && value != 0. => {
                *inertia = value;
                *inverse = 1. / value;
                Ok(())
            }
            _ => Err(LinearError::InvalidInput),
        }
    }
    /// ChVariablesShaft::GetShaft: the index of the shaft in its owner.
    pub fn shaft_index(&self) -> Option<usize> {
        match self.kind {
            Kind::Shaft { shaft, .. } => shaft,
            _ => None,
        }
    }
    /// ChVariablesShaft::SetShaft. Refused for the other kinds.
    pub fn set_shaft_index(&mut self, index: Option<usize>) -> Result<(), LinearError> {
        match &mut self.kind {
            Kind::Shaft { shaft, .. } => {
                *shaft = index;
                Ok(())
            }
            _ => Err(LinearError::InvalidInput),
        }
    }
    /// ChVariablesBody::GetUserData and ChVariablesNode::GetUserData: an opaque tag in place of a pointer.
    pub fn user_data(&self) -> Option<u64> {
        self.user_data
    }
    /// ChVariablesBody::SetUserData and ChVariablesNode::SetUserData. Refused for the kinds without user data.
    pub fn set_user_data(&mut self, tag: Option<u64>) -> Result<(), LinearError> {
        match self.kind {
            Kind::OwnBody(_) | Kind::SharedBody(_) | Kind::Node(_) => {
                self.user_data = tag;
                Ok(())
            }
            _ => Err(LinearError::InvalidInput),
        }
    }

    /// The `operator=` of the ChVariables classes: copy every field of `other`, which must be of the same class.
    /// ChVariablesShaft::operator= of C++ does not copy the inverse inertia (src/chrono/solver/ChVariablesShaft.cpp:29); with
    /// `compiled_quirks` this block keeps its own inverse, as compiled. Refused for another class, with this block unchanged.
    pub fn assign_from(&mut self, other: &Self, compiled_quirks: bool) -> Result<(), LinearError> {
        if self.class_name() != other.class_name() || self.dof() != other.dof() {
            return Err(LinearError::InvalidInput);
        }
        let kept = self.shaft_inverse_inertia();
        *self = other.clone();
        if let (true, Some(old), Kind::Shaft { inverse, .. }) =
            (compiled_quirks, kept, &mut self.kind)
        {
            *inverse = old;
        }
        Ok(())
    }

    pub fn dof(&self) -> usize {
        self.state.len()
    }
    /// True for a block whose mass matrix is diagonal: ChVariablesGenericDiagonalMass, ChVariablesNode and ChVariablesShaft.
    pub fn is_diagonal(&self) -> bool {
        match self.kind {
            Kind::Generic => self.inverse.is_none(),
            Kind::Node(_) | Kind::Shaft { .. } => true,
            Kind::OwnBody(_) | Kind::SharedBody(_) => false,
        }
    }
    pub fn is_active(&self) -> bool {
        !self.disabled
    }
    pub fn is_disabled(&self) -> bool {
        self.disabled
    }
    pub fn set_disabled(&mut self, disabled: bool) {
        self.disabled = disabled;
    }
    pub fn offset(&self) -> u32 {
        self.offset
    }
    pub fn set_offset(&mut self, offset: u32) {
        self.offset = offset;
    }
    pub fn state(&self) -> &[f64] {
        &self.state
    }
    pub fn force(&self) -> &[f64] {
        &self.force
    }
    /// The stored mass of a generic block: row-major for a dense block, the diagonal for a diagonal one. The other kinds keep
    /// their mass in the fields of their class and give an empty slice: read [Self::mass_matrix].
    pub fn mass(&self) -> &[f64] {
        &self.mass
    }
    /// The stored inverse of a dense generic block; None for the other blocks (see [Self::inverse_mass_matrix]).
    pub fn inverse_mass(&self) -> Option<&[f64]> {
        self.inverse.as_deref()
    }
    /// The mass matrix of any block in the layout of [Self::mass]: body blocks give their 6 × 6 matrix diag(m, m, m, J), node
    /// and shaft blocks their diagonal; a shared body block without its record gives an empty vector.
    pub fn mass_matrix(&self) -> Cow<'_, [f64]> {
        match &self.kind {
            Kind::Generic => Cow::Borrowed(&self.mass),
            Kind::OwnBody(_) | Kind::SharedBody(_) => Cow::Owned(
                body_record(&self.kind)
                    .map_or_else(|_| Vec::new(), |m| body_matrix(m.mass, &m.inertia)),
            ),
            Kind::Node(m) => Cow::Owned(vec![*m; 3]),
            Kind::Shaft { inertia, .. } => Cow::Owned(vec![*inertia]),
        }
    }
    /// The inverse mass matrix of a dense generic block or of a body block (diag(1/m, 1/m, 1/m, J⁻¹)).
    pub fn inverse_mass_matrix(&self) -> Option<Cow<'_, [f64]>> {
        match &self.kind {
            Kind::Generic => self.inverse.as_deref().map(Cow::Borrowed),
            Kind::OwnBody(_) | Kind::SharedBody(_) => body_record(&self.kind)
                .ok()
                .map(|m| Cow::Owned(body_matrix(m.inv_mass, &m.inv_inertia))),
            _ => None,
        }
    }
    pub fn set_state(&mut self, v: &[f64]) -> Result<(), LinearError> {
        assign(&mut self.state, v)
    }
    pub fn set_force(&mut self, v: &[f64]) -> Result<(), LinearError> {
        assign(&mut self.force, v)
    }
    /// Generic blocks only: the other kinds use their own setters.
    pub fn set_mass(&mut self, v: &[f64]) -> Result<(), LinearError> {
        if self.kind != Kind::Generic {
            return Err(LinearError::InvalidInput);
        }
        assign(&mut self.mass, v)
    }
    /// Dense blocks only. The caller supplies the inverse coefficients.
    pub fn set_inverse_mass(&mut self, v: &[f64]) -> Result<(), LinearError> {
        assign(self.inverse.as_mut().ok_or(LinearError::InvalidInput)?, v)
    }

    /// Apply the stored dense inverse or perform componentwise division.
    /// Returns an error on division by zero or a nonfinite result.
    pub fn inverse_times(&self, x: &[f64]) -> Result<Vec<f64>, LinearError> {
        validate(x, self.dof())?;
        match &self.kind {
            Kind::Generic => {}
            Kind::OwnBody(_) | Kind::SharedBody(_) => {
                let m = body_record(&self.kind)?;
                let (v, w) = x.split_at(3);
                let linear = v.iter().map(|v| m.inv_mass * v);
                let angular = m.inv_inertia.iter().map(|row| row_dot(row, w));
                return linear.chain(angular).map(checked).collect();
            }
            Kind::Node(mass) => {
                let inv = 1. / mass;
                return x.iter().map(|v| checked(inv * v)).collect();
            }
            Kind::Shaft { inverse, .. } => return x.iter().map(|v| checked(inverse * v)).collect(),
        }
        match &self.inverse {
            Some(m) => m
                .chunks(self.dof())
                .map(|row| checked(dot(row, x)))
                .collect(),
            None => x
                .iter()
                .zip(&self.mass)
                .map(|(v, d)| checked(v / d))
                .collect(),
        }
    }

    /// Add the local product to an existing vector. Failed products and
    /// accumulations leave the destination unchanged.
    pub fn add_mass_times(&self, result: &mut [f64], x: &[f64]) -> Result<(), LinearError> {
        validate(result, self.dof())?;
        validate(x, self.dof())?;
        self.add(result, Some(x), 1.)
    }

    fn range(&self) -> Result<std::ops::Range<usize>, LinearError> {
        let i = self.offset as usize;
        Ok(i..i.checked_add(self.dof()).ok_or(LinearError::InvalidInput)?)
    }

    /// Accumulate the scaled product in the global block at this offset.
    pub fn add_mass_times_into(
        &self,
        result: &mut [f64],
        x: &[f64],
        scale: f64,
    ) -> Result<(), LinearError> {
        let range = self.range()?;
        let x = x.get(range.clone()).ok_or(LinearError::InvalidInput)?;
        let y = result.get_mut(range).ok_or(LinearError::InvalidInput)?;
        self.add(y, Some(x), scale)
    }

    /// Accumulate the scaled mass diagonal starting at the global offset.
    pub fn add_mass_diagonal_into(
        &self,
        result: &mut [f64],
        scale: f64,
    ) -> Result<(), LinearError> {
        let y = result
            .get_mut(self.range()?)
            .ok_or(LinearError::InvalidInput)?;
        self.add(y, None, scale)
    }

    fn add(&self, y: &mut [f64], x: Option<&[f64]>, scale: f64) -> Result<(), LinearError> {
        if !scale.is_finite() {
            return Err(LinearError::InvalidInput);
        }
        let mut next = Vec::with_capacity(self.dof());
        if self.kind != Kind::Generic {
            self.add_kind(&mut next, y, x, scale)?;
            y.copy_from_slice(&next);
            return Ok(());
        }
        for (i, &old) in y.iter().enumerate() {
            let product = match (self.is_diagonal(), x) {
                (true, Some(x)) => self.mass[i] * x[i],
                (true, None) => self.mass[i],
                (false, Some(x)) => dot(&self.mass[i * x.len()..(i + 1) * x.len()], x),
                (false, None) => self.mass[i * (self.dof() + 1)],
            };
            next.push(checked(old + scale * product)?);
        }
        y.copy_from_slice(&next);
        Ok(())
    }

    // The products of the kinds, in the operation order of their C++ classes: `scale` is 1 for AddMassTimesVector.
    fn add_kind(
        &self,
        next: &mut Vec<f64>,
        y: &[f64],
        x: Option<&[f64]>,
        scale: f64,
    ) -> Result<(), LinearError> {
        let plain = scale == 1. && x.is_some();
        let push = |next: &mut Vec<f64>, value: f64| -> Result<(), LinearError> {
            next.push(checked(value)?);
            Ok(())
        };
        match (&self.kind, x) {
            (Kind::OwnBody(_) | Kind::SharedBody(_), _) => {
                let m = body_record(&self.kind)?;
                for i in 0..3 {
                    let value = match x {
                        // AddMassTimesVector: mass * x; AddMassTimesVectorInto: (ca * mass) * x.
                        Some(x) if plain => y[i] + m.mass * x[i],
                        Some(x) => y[i] + scale * m.mass * x[i],
                        None => y[i] + scale * m.mass,
                    };
                    push(next, value)?;
                }
                for (i, row) in m.inertia.iter().enumerate() {
                    let value = match x {
                        Some(x) if plain => y[3 + i] + row_dot(row, &x[3..]),
                        Some(x) => y[3 + i] + scale * row_dot(row, &x[3..]),
                        None => y[3 + i] + scale * row[i],
                    };
                    push(next, value)?;
                }
            }
            (Kind::Node(mass), _) | (Kind::Shaft { inertia: mass, .. }, _) => {
                for (i, &old) in y.iter().enumerate() {
                    let value = match x {
                        Some(x) if plain => old + mass * x[i],
                        Some(x) => old + scale * mass * x[i],
                        None => old + scale * mass,
                    };
                    push(next, value)?;
                }
            }
            (Kind::Generic, _) => unreachable!("generic blocks use their matrices"),
        }
        Ok(())
    }

    /// Overwrite the mass at `(start_row + offset, start_column + offset)`.
    /// Dense blocks include every zero. Diagonal blocks touch only diagonal entries.
    pub fn paste_mass_into(
        &self,
        matrix: &mut SparseMatrix,
        start_row: usize,
        start_column: usize,
        scale: f64,
    ) -> Result<(), LinearError> {
        let offset = self.offset as usize;
        let row = start_row
            .checked_add(offset)
            .ok_or(LinearError::InvalidInput)?;
        let col = start_column
            .checked_add(offset)
            .ok_or(LinearError::InvalidInput)?;
        match &self.kind {
            Kind::Generic => matrix.overwrite_block(
                [row, col],
                self.dof(),
                self.is_diagonal(),
                &self.mass,
                scale,
            ),
            Kind::OwnBody(_) | Kind::SharedBody(_) => {
                // C++ sets the 3 mass entries, then the 9 entries of the inertia, zeros included. Both go into a copy that
                // replaces the matrix only when both succeed, so that a refused paste changes nothing.
                let m = body_record(&self.kind)?;
                let inertia: Vec<f64> = m.inertia.iter().flatten().copied().collect();
                let mut copy = matrix.clone();
                copy.overwrite_block([row, col], 3, true, &[m.mass; 3], scale)?;
                copy.overwrite_block(
                    [
                        row.checked_add(3).ok_or(LinearError::InvalidInput)?,
                        col + 3,
                    ],
                    3,
                    false,
                    &inertia,
                    scale,
                )?;
                *matrix = copy;
                Ok(())
            }
            Kind::Node(mass) => matrix.overwrite_block([row, col], 3, true, &[*mass; 3], scale),
            Kind::Shaft { inertia, .. } => {
                matrix.overwrite_block([row, col], 1, true, &[*inertia], scale)
            }
        }
    }

    /// The JSON archive of the ArchiveOut of the class of this block, under the name `variables`: the ChVariables fields and
    /// the mass data that the class writes (the body mass and inertia, the node mass, the shaft inertia, the shared record
    /// as a new object). Keys are sorted and the text is compact. Generic blocks give [Self::metadata_json].
    pub fn archive_json(&self) -> Option<String> {
        let mut record = Object::parse_archive(&self.metadata_json())?
            .object("variables")?
            .clone();
        match &self.kind {
            Kind::Generic => return Some(self.metadata_json()),
            Kind::OwnBody(m) => {
                archive_number(&mut record, "mass", m.mass);
                let mut matrix = Object::archive_components([]);
                matrix.insert_integer("rows", 3);
                matrix.insert_integer("columns", 3);
                matrix.insert_integer("_version_N6chrono26ChMatrix_dense_version_tagE", 1);
                matrix.insert_archive_numbers("data", &m.inertia.concat());
                record.insert_object("inertia", matrix);
            }
            Kind::SharedBody(shared) => record.insert_object(
                "sharedmass",
                shared.as_ref()?.get().record(Some(1_000_000_001)),
            ),
            Kind::Node(m) => archive_number(&mut record, "mass", *m),
            Kind::Shaft { inertia, .. } => archive_number(&mut record, "m_inertia", *inertia),
        }
        record.insert_integer(&format!("_version_{}", self.class_name()), 0);
        Object::archive_record([("variables", record)]).to_archive()
    }

    /// The ArchiveIn of the class of this block: read a record of [Self::archive_json] or of C++. The class and the degree
    /// count must match; the mass data goes through the setters of the class (a shared block gets a new [BodyMass] with the
    /// archived mass and unit inertia, as C++ allocates it). Refused with the block unchanged.
    pub fn read_archive(&mut self, text: &str) -> Result<(), LinearError> {
        if self.kind == Kind::Generic {
            return self.read_metadata(text);
        }
        let root = archive_root(text)?;
        let record = root
            .object("variables")
            .filter(|_| root.only_keys(&["variables"]))
            .ok_or(LinearError::InvalidInput)?;
        let class = format!("_version_{}", self.class_name());
        let base = [
            "_version_N6chrono11ChVariablesE",
            "ndof",
            "disabled",
            "offset",
            class.as_str(),
        ];
        let extra: &[&str] = match self.kind {
            Kind::OwnBody(_) => &["mass", "inertia"],
            Kind::SharedBody(_) => &["sharedmass"],
            Kind::Node(_) => &["mass"],
            _ => &["m_inertia"],
        };
        let keys: Vec<&str> = base.iter().chain(extra).copied().collect();
        if !record.only_keys(&keys) || record.id(&class) != Some(0) {
            return Err(LinearError::InvalidInput);
        }
        let mut next = self.clone();
        let metadata = format!(
            r#"{{"variables":{{"_version_N6chrono11ChVariablesE":{},"ndof":{},"disabled":{},"offset":{}}}}}"#,
            record.id(base[0]).ok_or(LinearError::InvalidInput)?,
            record.id("ndof").ok_or(LinearError::InvalidInput)?,
            record
                .boolean("disabled")
                .ok_or(LinearError::InvalidInput)?,
            record.id("offset").ok_or(LinearError::InvalidInput)?
        );
        next.read_metadata(&metadata)?;
        match next.kind {
            Kind::OwnBody(_) => {
                let matrix = record.object("inertia").ok_or(LinearError::InvalidInput)?;
                let data = matrix.numbers("data").ok_or(LinearError::InvalidInput)?;
                if !matrix.only_keys(&[
                    "_version_N6chrono26ChMatrix_dense_version_tagE",
                    "rows",
                    "columns",
                    "data",
                ]) || matrix.id("rows") != Some(3)
                    || matrix.id("columns") != Some(3)
                    || data.len() != 9
                {
                    return Err(LinearError::InvalidInput);
                }
                let inertia = [
                    [data[0], data[1], data[2]],
                    [data[3], data[4], data[5]],
                    [data[6], data[7], data[8]],
                ];
                next.set_body_mass(record.number("mass").ok_or(LinearError::InvalidInput)?)?;
                next.set_body_inertia(inertia)?;
            }
            Kind::SharedBody(_) => {
                let mut mass = BodyMass::default();
                mass.set_mass(read_body_mass(
                    record
                        .object("sharedmass")
                        .ok_or(LinearError::InvalidInput)?,
                    true,
                )?)?;
                next.kind = Kind::SharedBody(Some(SharedBodyMass::new(mass)));
            }
            Kind::Node(_) => {
                next.set_node_mass(record.number("mass").ok_or(LinearError::InvalidInput)?)?
            }
            _ => next.set_shaft_inertia(
                record
                    .number("m_inertia")
                    .ok_or(LinearError::InvalidInput)?,
            )?,
        }
        *self = next;
        Ok(())
    }

    /// Chrono's Linux JSON archive stores only the degree count, disabled
    /// flag and offset. It does not include the mass, state or force arrays.
    pub fn metadata_json(&self) -> String {
        format!(
            r#"{{"variables":{{"_version_N6chrono11ChVariablesE":0,"ndof":{},"disabled":{},"offset":{}}}}}"#,
            self.dof(),
            self.disabled,
            self.offset
        )
    }

    /// Restore a named ChVariables metadata record to a compatible block.
    /// A mismatched dimension is rejected to avoid invalidating its storage.
    pub fn read_metadata(&mut self, text: &str) -> Result<(), LinearError> {
        const VERSION: &str = "_version_N6chrono11ChVariablesE";
        if text.len() > 4096 {
            return Err(LinearError::InvalidInput);
        }
        let root = Object::parse_archive(text).ok_or(LinearError::InvalidInput)?;
        let obj = root.object("variables").ok_or(LinearError::InvalidInput)?;
        if !root.only_keys(&["variables"])
            || !obj.only_keys(&[VERSION, "ndof", "disabled", "offset"])
            || obj.id(VERSION) != Some(0)
            || obj.id("ndof") != Some(self.dof() as u32)
        {
            return Err(LinearError::InvalidInput);
        }
        let offset = obj.id("offset").ok_or(LinearError::InvalidInput)?;
        let disabled = obj.boolean("disabled").ok_or(LinearError::InvalidInput)?;
        self.offset = offset;
        self.disabled = disabled;
        Ok(())
    }
}

/// The 6 × 6 row-major matrix diag(m, m, m, J).
fn body_matrix(mass: f64, inertia: &Matrix3) -> Vec<f64> {
    let mut out = vec![0.; 36];
    for i in 0..3 {
        out[i * 7] = mass;
        for j in 0..3 {
            out[(3 + i) * 6 + 3 + j] = inertia[i][j];
        }
    }
    out
}

/// A C++ JSON archive (or one of this crate) as compact text with sorted keys, so that two archives of one record compare
/// equal. None for text that is not an archive or longer than 1 MiB.
pub fn canonical_archive(text: &str) -> Option<String> {
    if text.len() > 1 << 20 {
        return None;
    }
    Object::parse_archive(text)?.to_archive()
}

#[cfg(test)]
mod tests {
    use super::*;

    // Blocks, descriptors and their shared mass records can move to another thread, as before the shared kinds.
    #[test]
    fn variables_and_descriptors_are_send() {
        fn send<T: Send>() {}
        send::<Variables>();
        send::<SharedBodyMass>();
        send::<crate::descriptor::SystemDescriptor>();
        send::<crate::physics::System>();
    }
}
