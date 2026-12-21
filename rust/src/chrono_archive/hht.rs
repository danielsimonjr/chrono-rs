//! ChTimestepperHHT v0 and ChTimestepperImplicit v1 JSON. The implicit
//! base writes an unnamed version and four Newton controls directly,
//! skipping ChTimestepper's verbosity and type fields.
use super::{Object, MAX_BYTES, MAX_ID};
use crate::constrained_hht::{AdaptiveHht, StepControl};

const CLASS: &str = "ChTimestepperHHT";
const VERSION: &str = "_version_ChTimestepperHHT";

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
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let o = root.object("timestepper")?;
        if !root.only_keys(&["timestepper"]) || o.id(VERSION)? != 0 || o.id("_version")? != 1 {
            return None;
        }
        let object_id = if o.contains("_type") {
            if o.string("_type")? != CLASS {
                return None;
            }
            Some(o.id("_object_ID")?)
        } else {
            None
        };
        if o.keys().count() != if object_id.is_some() { 11 } else { 9 } {
            return None;
        }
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
        let mut o = Object::default();
        if let Some(id) = self.object_id {
            o.insert_text("_type", CLASS);
            o.insert_integer("_object_ID", id);
        }
        o.insert_integer(VERSION, 0);
        o.insert_integer("_version", 1);
        o.insert_integer("max_iters", a.max_iterations as u32);
        o.insert_number("reltol", self.relative_tolerance);
        o.insert_number("abstolS", a.state_tolerance);
        o.insert_number("abstolL", a.multiplier_tolerance);
        let (beta, gamma) = a.coefficients();
        o.insert_number("alpha", a.alpha);
        o.insert_number("beta", beta);
        o.insert_number("gamma", gamma);
        let mut root = Object::default();
        root.insert_object("timestepper", o);
        root.to_archive()
    }
}
