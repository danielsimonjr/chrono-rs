//! ChTimestepperExplicit settings, including optional ChConstrParms.
use super::{
    hht::{encode, record, timestepper},
    Object, MAX_ID,
};
use crate::timestepper::{ConstraintPenalty, ExplicitMethod, ExplicitStepper};

/// A standalone explicit integrator. The nested penalty is always a
/// pointer, even when the integrator itself is written by value.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExplicitArchive {
    pub object_id: Option<u32>,
    pub penalty_id: Option<u32>,
    pub settings: ExplicitStepper,
}

impl ExplicitArchive {
    pub fn from_json(text: &str) -> Option<Self> {
        let classes = ExplicitMethod::ALL.map(ExplicitMethod::class);
        let (o, object_id, kind) = record(text, &classes, 3)?;
        let (penalty_id, penalty) = read_penalty(&o, object_id)?;
        Some(Self {
            object_id,
            penalty_id,
            settings: ExplicitStepper {
                method: ExplicitMethod::ALL[kind],
                penalty,
            },
        })
    }

    /// Export model-supplied penalty coefficients. As in Chrono, time,
    /// state, derivative and lumping error are not serialized.
    pub fn to_json(&self) -> Option<String> {
        write_explicit(
            self.settings.method.class(),
            self.object_id,
            self.penalty_id,
            self.settings.penalty,
        )
    }
}

/// By-value ChTimestepperExplicitProjected record. Construct the inner
/// method and the stabilization controls separately when loading.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ProjectedExplicitArchive {
    pub penalty_id: Option<u32>,
    pub penalty: Option<ConstraintPenalty>,
}

impl ProjectedExplicitArchive {
    const CLASS: &'static str = "ChTimestepperExplicitProjected";

    pub fn from_json(text: &str) -> Option<Self> {
        let (o, object_id, _) = record(text, &[Self::CLASS], 3)?;
        if object_id.is_some() {
            return None;
        }
        let (penalty_id, penalty) = read_penalty(&o, None)?;
        Some(Self {
            penalty_id,
            penalty,
        })
    }

    pub fn to_json(&self) -> Option<String> {
        write_explicit(Self::CLASS, None, self.penalty_id, self.penalty)
    }
}

fn read_penalty(
    o: &Object,
    object_id: Option<u32>,
) -> Option<(Option<u32>, Option<ConstraintPenalty>)> {
    let c = o.object("c_penalty")?;
    let (penalty_id, penalty) = if c.contains("_reference_ID") {
        if !c.only_keys(&["_reference_ID"]) || c.id("_reference_ID")? != 0 {
            return None;
        }
        (None, None)
    } else {
        let id = c.id("_object_ID")?;
        if !(1..=MAX_ID).contains(&id)
            || Some(id) == object_id
            || c.keys().count() != 4
            || c.id("_version")? != 1
        {
            return None;
        }
        let value = ConstraintPenalty {
            stiffness: c.number("Ck_penalty")?,
            damping: c.number("Cr_penalty")?,
            error: 0.,
        };
        if !value.valid() {
            return None;
        }
        (Some(id), Some(value))
    };
    Some((penalty_id, penalty))
}

fn write_explicit(
    class: &str,
    object_id: Option<u32>,
    penalty_id: Option<u32>,
    penalty: Option<ConstraintPenalty>,
) -> Option<String> {
    if object_id.is_some_and(|id| !(1..=MAX_ID).contains(&id)) {
        return None;
    }
    let mut o = timestepper(class, object_id);
    let mut c = Object::default();
    match (penalty_id, penalty) {
        (None, None) => c.insert_integer("_reference_ID", 0),
        (Some(id), Some(value))
            if (1..=MAX_ID).contains(&id) && Some(id) != object_id && value.valid() =>
        {
            c.insert_integer("_object_ID", id);
            c.insert_integer("_version", 1);
            c.insert_number("Ck_penalty", value.stiffness);
            c.insert_number("Cr_penalty", value.damping);
        }
        _ => return None,
    }
    o.insert_object("c_penalty", c);
    encode(o)
}
