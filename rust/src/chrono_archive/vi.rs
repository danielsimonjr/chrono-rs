//! Shared standalone ChSolver and ChIterativeSolverVI JSON fields.
use super::{Object, MAX_BYTES, MAX_ID};

const PARENT_VERSIONS: [&str; 2] = [
    "_version_N6chrono19ChIterativeSolverVIE",
    "_version_N6chrono8ChSolverE",
];

pub(super) struct ViSettings {
    pub object_id: Option<u32>,
    pub verbose: bool,
    pub warm_start: bool,
    pub tolerance: f64,
    pub omega: f64,
    pub sharpness_lambda: f64,
    pub max_iterations: usize,
}

impl ViSettings {
    pub fn validate(&self) -> Option<()> {
        if self.object_id.is_some_and(|id| !(1..=MAX_ID).contains(&id))
            || !(1..=i32::MAX as usize).contains(&self.max_iterations)
            || !self.tolerance.is_finite()
            || self.tolerance < 0.
            || [self.omega, self.sharpness_lambda]
                .iter()
                .any(|&v| !v.is_finite() || v <= 0.)
        {
            return None;
        }
        Some(())
    }

    /// Decode all ten common fields and the optional shared_ptr pair.
    /// The caller must decode exactly extra_fields additional required keys.
    pub fn read<T>(
        text: &str,
        class: &str,
        solver_type: &str,
        extra_fields: usize,
        decode: impl FnOnce(Self, &Object) -> Option<T>,
    ) -> Option<T> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let o = root.object("solver")?;
        if !root.only_keys(&["solver"])
            || o.string("solver_type")? != solver_type
            || o.id(&format!("_version_{class}"))? != 0
            || PARENT_VERSIONS.iter().any(|tag| o.id(tag) != Some(0))
        {
            return None;
        }
        let object_id = if o.contains("_type") {
            if o.string("_type")? != class {
                return None;
            }
            Some(o.id("_object_ID")?)
        } else {
            None
        };
        if o.keys().count() != extra_fields + if object_id.is_some() { 12 } else { 10 } {
            return None;
        }
        let vi = Self {
            object_id,
            verbose: o.boolean("verbose")?,
            warm_start: o.boolean("m_warm_start")?,
            tolerance: o.number("m_tolerance")?,
            omega: o.number("m_omega")?,
            sharpness_lambda: o.number("m_shlambda")?,
            max_iterations: o.id("m_max_iterations")? as usize,
        };
        vi.validate()?;
        decode(vi, o)
    }

    pub fn write(
        &self,
        class: &str,
        solver_type: &str,
        encode: impl FnOnce(&mut Object),
    ) -> Option<String> {
        self.validate()?;
        let mut o = Object::default();
        if let Some(id) = self.object_id {
            o.insert_text("_type", class);
            o.insert_integer("_object_ID", id);
        }
        o.insert_integer(&format!("_version_{class}"), 0);
        for tag in PARENT_VERSIONS {
            o.insert_integer(tag, 0);
        }
        o.insert_text("solver_type", solver_type);
        o.insert_boolean("verbose", self.verbose);
        o.insert_boolean("m_warm_start", self.warm_start);
        o.insert_integer("m_max_iterations", self.max_iterations as u32);
        o.insert_number("m_tolerance", self.tolerance);
        o.insert_number("m_omega", self.omega);
        o.insert_number("m_shlambda", self.sharpness_lambda);
        encode(&mut o);
        let mut root = Object::default();
        root.insert_object("solver", o);
        root.to_archive()
    }
}
