//! Shared standalone ChSolver and ChIterativeSolverVI JSON fields.
use super::{Object, MAX_BYTES, MAX_ID};

const PARENT_VERSIONS: [&str; 2] = [
    "_version_N6chrono19ChIterativeSolverVIE",
    "_version_N6chrono8ChSolverE",
];

#[derive(Clone, Copy)]
pub(super) struct ViClass {
    pub name: &'static str,
    /// None when ChIterativeSolverVI supplies the entire archive, with no
    /// version tag or fields of the derived class.
    pub own_fields: Option<usize>,
}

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

    /// Decode nine inherited fields and the optional shared_ptr pair.
    /// The caller must decode exactly the class-specific fields declared above.
    pub fn read<T>(
        text: &str,
        class: ViClass,
        solver_type: &str,
        decode: impl FnOnce(Self, &Object) -> Option<T>,
    ) -> Option<T> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let o = root.object("solver")?;
        if !root.only_keys(&["solver"])
            || o.string("solver_type")? != solver_type
            || PARENT_VERSIONS.iter().any(|tag| o.id(tag) != Some(0))
        {
            return None;
        }
        let object_id = if o.contains("_type") {
            if o.string("_type")? != class.name {
                return None;
            }
            Some(o.id("_object_ID")?)
        } else {
            None
        };
        let mut count = if object_id.is_some() { 11 } else { 9 };
        if let Some(fields) = class.own_fields {
            if o.id(&format!("_version_{}", class.name))? != 0 {
                return None;
            }
            count += fields + 1;
        }
        if o.keys().count() != count {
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
        class: ViClass,
        solver_type: &str,
        encode: impl FnOnce(&mut Object),
    ) -> Option<String> {
        self.validate()?;
        let mut o = Object::default();
        if let Some(id) = self.object_id {
            o.insert_text("_type", class.name);
            o.insert_integer("_object_ID", id);
        }
        if class.own_fields.is_some() {
            o.insert_integer(&format!("_version_{}", class.name), 0);
        }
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
