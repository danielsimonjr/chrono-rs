//! Implicit timestepper v0 JSON. The implicit v1
//! base writes an unnamed version and four Newton controls directly,
//! skipping ChTimestepper's verbosity and type fields.
use super::{Object, MAX_BYTES, MAX_ID};
use crate::constrained_hht::{
    AdaptiveHht, ImplicitMethod, ImplicitSettings, NewmarkSettings, StepControl,
};

const CLASS: &str = "ChTimestepperHHT";
const NEWMARK: &str = "ChTimestepperNewmark";

/// Standalone HHT settings. A restored timestepper starts a fresh
/// integration with default step control and Jacobian update strategy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HhtArchive {
    /// Some for shared pointers, None for by-value records.
    pub object_id: Option<u32>,
    pub settings: AdaptiveHht,
    pub relative_tolerance: f64,
}

impl Default for HhtArchive {
    fn default() -> Self {
        Self {
            object_id: None,
            settings: AdaptiveHht::default(),
            relative_tolerance: StepControl::default().relative_tolerance,
        }
    }
}

impl HhtArchive {
    /// Validate controls and initialize a fresh controller with the
    /// restored relative tolerance. No adaptive history is serialized.
    pub fn configuration(&self) -> Option<(AdaptiveHht, StepControl)> {
        let a = self.settings;
        if self.object_id.is_some_and(|id| !(1..=MAX_ID).contains(&id))
            || !(1..=i32::MAX as usize).contains(&a.max_iterations)
            || !(-1. / 3.0..=0.).contains(&a.alpha)
            || !self.relative_tolerance.is_finite()
            || self.relative_tolerance < 0.
            || [a.state_tolerance, a.multiplier_tolerance]
                .iter()
                .any(|x| !x.is_finite() || *x <= 0.)
        {
            return None;
        }
        Some((
            a,
            StepControl {
                relative_tolerance: self.relative_tolerance,
                ..StepControl::default()
            },
        ))
    }

    /// Read a standalone record named timestepper. The stored beta and
    /// gamma must agree with the HHT coefficients for the given alpha.
    pub fn from_json(text: &str) -> Option<Self> {
        let (o, object_id, _) = record(text, &[CLASS], 9)?;
        let archive = Self {
            object_id,
            relative_tolerance: o.number("reltol")?,
            settings: AdaptiveHht {
                max_iterations: o.id("max_iters")? as usize,
                state_tolerance: o.number("abstolS")?,
                multiplier_tolerance: o.number("abstolL")?,
                alpha: o.number("alpha")?,
            },
        };
        archive.configuration()?;
        (archive.settings.coefficients() == (o.number("beta")?, o.number("gamma")?))
            .then_some(archive)
    }

    /// Export the inherited Newton fields and all three HHT parameters.
    pub fn to_json(&self) -> Option<String> {
        let (a, _) = self.configuration()?;
        let mut o = implicit(
            CLASS,
            self.object_id,
            a.max_iterations,
            self.relative_tolerance,
            a.state_tolerance,
            a.multiplier_tolerance,
        );
        let (beta, gamma) = a.coefficients();
        o.insert_number("alpha", a.alpha);
        o.insert_number("beta", beta);
        o.insert_number("gamma", gamma);
        encode(o)
    }
}

/// A standalone ChTimestepperNewmark record. Acceptance of a terminated
/// solve and the Jacobian update method are not archived by Chrono.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NewmarkArchive {
    pub object_id: Option<u32>,
    pub settings: NewmarkSettings,
}

impl NewmarkArchive {
    pub fn from_json(text: &str) -> Option<Self> {
        let (o, object_id, _) = record(text, &[NEWMARK], 8)?;
        let settings = NewmarkSettings {
            gamma: o.number("gamma")?,
            beta: o.number("beta")?,
            max_iterations: o.id("max_iters")? as usize,
            relative_tolerance: o.number("reltol")?,
            state_tolerance: o.number("abstolS")?,
            multiplier_tolerance: o.number("abstolL")?,
            ..Default::default()
        };
        settings.valid().then_some(Self {
            object_id,
            settings,
        })
    }

    pub fn to_json(&self) -> Option<String> {
        let a = self.settings;
        if !a.valid() || self.object_id.is_some_and(|id| !(1..=MAX_ID).contains(&id)) {
            return None;
        }
        let mut o = implicit(
            NEWMARK,
            self.object_id,
            a.max_iterations,
            a.relative_tolerance,
            a.state_tolerance,
            a.multiplier_tolerance,
        );
        o.insert_number("beta", a.beta);
        o.insert_number("gamma", a.gamma);
        encode(o)
    }
}

/// Implicit methods that archive only the four inherited Newton controls.
/// ChSystem recovery speed and acceptance of terminated solves are transient.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImplicitArchive {
    pub object_id: Option<u32>,
    pub method: ImplicitMethod,
    pub settings: ImplicitSettings,
}

impl ImplicitArchive {
    pub fn from_json(text: &str) -> Option<Self> {
        let classes = ImplicitMethod::ALL.map(ImplicitMethod::class);
        let (o, object_id, kind) = record(text, &classes, 6)?;
        let settings = ImplicitSettings {
            max_iterations: o.id("max_iters")? as usize,
            relative_tolerance: o.number("reltol")?,
            state_tolerance: o.number("abstolS")?,
            multiplier_tolerance: o.number("abstolL")?,
            ..Default::default()
        };
        settings.valid().then_some(Self {
            object_id,
            method: ImplicitMethod::ALL[kind],
            settings,
        })
    }

    pub fn to_json(&self) -> Option<String> {
        let a = self.settings;
        if !a.valid() || self.object_id.is_some_and(|id| !(1..=MAX_ID).contains(&id)) {
            return None;
        }
        encode(implicit(
            self.method.class(),
            self.object_id,
            a.max_iterations,
            a.relative_tolerance,
            a.state_tolerance,
            a.multiplier_tolerance,
        ))
    }
}

pub(super) fn record(
    text: &str,
    classes: &[&str],
    count: usize,
) -> Option<(Object, Option<u32>, usize)> {
    if text.len() > MAX_BYTES {
        return None;
    }
    let root = Object::parse_archive(text)?;
    let o = root.object("timestepper")?;
    let kind = classes
        .iter()
        .position(|name| o.contains(&format!("_version_{name}")))?;
    let class = classes[kind];
    if !root.only_keys(&["timestepper"])
        || o.id(&format!("_version_{class}"))? != 0
        || o.id("_version")? != 1
    {
        return None;
    }
    let id = if o.contains("_type") {
        if o.string("_type")? != class {
            return None;
        }
        let value = o.id("_object_ID")?;
        if !(1..=MAX_ID).contains(&value) {
            return None;
        }
        Some(value)
    } else {
        None
    };
    if o.keys().count() != count + 2 * usize::from(id.is_some()) {
        return None;
    }
    Some((o.clone(), id, kind))
}

pub(super) fn timestepper(class: &str, object_id: Option<u32>) -> Object {
    let mut o = Object::default();
    if let Some(id) = object_id {
        o.insert_text("_type", class);
        o.insert_integer("_object_ID", id);
    }
    o.insert_integer(&format!("_version_{class}"), 0);
    o.insert_integer("_version", 1);
    o
}

fn implicit(
    class: &str,
    object_id: Option<u32>,
    limit: usize,
    relative: f64,
    state: f64,
    multipliers: f64,
) -> Object {
    let mut o = timestepper(class, object_id);
    o.insert_integer("max_iters", limit as u32);
    o.insert_number("reltol", relative);
    o.insert_number("abstolS", state);
    o.insert_number("abstolL", multipliers);
    o
}

pub(super) fn encode(o: Object) -> Option<String> {
    let mut root = Object::default();
    root.insert_object("timestepper", o);
    root.to_archive()
}
