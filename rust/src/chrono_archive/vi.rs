//! Shared standalone ChSolver and ChIterativeSolverVI JSON fields.
use super::{Object, MAX_BYTES, MAX_ID};

const SOLVER_VERSION: &str = "_version_N6chrono8ChSolverE";
const VI_VERSION: &str = "_version_N6chrono19ChIterativeSolverVIE";

/// Every solver inherits its type, verbosity and base version from ChSolver.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct SolverMetadata {
    pub object_id: Option<u32>,
    pub verbose: bool,
}

impl SolverMetadata {
    pub fn read<T>(
        text: &str,
        class_name: &str,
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
            || o.id(SOLVER_VERSION)? != 0
        {
            return None;
        }
        let object_id = if o.contains("_type") {
            let id = o.id("_object_ID")?;
            if o.string("_type")? != class_name || !(1..=MAX_ID).contains(&id) {
                return None;
            }
            Some(id)
        } else {
            None
        };
        let count = if object_id.is_some() { 5 } else { 3 };
        if o.keys().count() != count + extra_fields {
            return None;
        }
        decode(
            Self {
                object_id,
                verbose: o.boolean("verbose")?,
            },
            o,
        )
    }

    pub fn write(
        &self,
        class_name: &str,
        solver_type: &str,
        encode: impl FnOnce(&mut Object),
    ) -> Option<String> {
        let mut o = Object::default();
        if let Some(id) = self.object_id {
            if !(1..=MAX_ID).contains(&id) {
                return None;
            }
            o.insert_text("_type", class_name);
            o.insert_integer("_object_ID", id);
        }
        o.insert_integer(SOLVER_VERSION, 0);
        o.insert_text("solver_type", solver_type);
        o.insert_boolean("verbose", self.verbose);
        encode(&mut o);
        let mut root = Object::default();
        root.insert_object("solver", o);
        root.to_archive()
    }
}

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
        let extra_fields = 6 + class.own_fields.map_or(0, |n| n + 1);
        SolverMetadata::read(text, class.name, solver_type, extra_fields, |base, o| {
            if o.id(VI_VERSION)? != 0
                || (class.own_fields.is_some() && o.id(&format!("_version_{}", class.name))? != 0)
            {
                return None;
            }
            let vi = Self {
                object_id: base.object_id,
                verbose: base.verbose,
                warm_start: o.boolean("m_warm_start")?,
                tolerance: o.number("m_tolerance")?,
                omega: o.number("m_omega")?,
                sharpness_lambda: o.number("m_shlambda")?,
                max_iterations: o.id("m_max_iterations")? as usize,
            };
            vi.validate()?;
            decode(vi, o)
        })
    }

    pub fn write(
        &self,
        class: ViClass,
        solver_type: &str,
        encode: impl FnOnce(&mut Object),
    ) -> Option<String> {
        self.validate()?;
        SolverMetadata {
            object_id: self.object_id,
            verbose: self.verbose,
        }
        .write(class.name, solver_type, |o| {
            if class.own_fields.is_some() {
                o.insert_integer(&format!("_version_{}", class.name), 0);
            }
            o.insert_integer(VI_VERSION, 0);
            o.insert_boolean("m_warm_start", self.warm_start);
            o.insert_integer("m_max_iterations", self.max_iterations as u32);
            o.insert_number("m_tolerance", self.tolerance);
            o.insert_number("m_omega", self.omega);
            o.insert_number("m_shlambda", self.sharpness_lambda);
            encode(o);
        })
    }
}
