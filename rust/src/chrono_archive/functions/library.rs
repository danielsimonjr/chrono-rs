//! Class creation and explicit shared ownership across scalar ChArchiveJSON documents.
use super::{operator, Functions, Law, Operator, Sample};
use crate::{
    chrono_archive::{archive_class, MAX_BYTES, MAX_ID},
    vehicle_json::Object,
};
use std::collections::{BTreeMap, BTreeSet};

const LIMIT: usize = 4096;
const BASE: &str = "N6chrono10ChFunctionE";
const OPERANDS: [&str; 2] = ["m_first_fun", "m_second_fun"];

/// Named scalar functions and their shared operator operands. A library
/// owns all its nodes. Identity tokens are stable only within this library.
/// Local archive IDs are independent across loads. Pass explicit external
/// bindings to link documents, or export with no bindings for a standalone copy.
///
/// Constructor tags are `ChFunctionConst`, `ChFunctionRamp`, `ChFunctionSine`,
/// `ChFunctionPoly`, `ChFunctionPoly23`, `ChFunctionPoly345`, `ChFunctionConstAcc`,
/// `ChFunctionCycloidal` and `ChFunctionOperator`. References must resolve to
/// a completed definition or an explicit external binding of the same class.
///
/// Up to 4096 nodes, names, class aliases and bindings each. Names are 1–128
/// ASCII letters, digits, periods, underscores or hyphens. Documents use
/// the root key `function`, the standard 4 MiB archive limit, 16 nested
/// JSON objects and up to 32 graph levels across external references.
#[derive(Default)]
pub struct FunctionLibrary {
    functions: Functions,
    names: BTreeMap<String, u32>,
    classes: BTreeMap<String, &'static str>,
}

fn valid(name: &str) -> bool {
    (1..=128).contains(&name.len())
        && name
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"_-.".contains(&b))
}

impl FunctionLibrary {
    /// Register a local constructor alias for an existing concrete scalar
    /// class. Export always uses the concrete tag. Built-ins cannot be replaced.
    pub fn register_class(&mut self, alias: &str, class: &str) -> Option<()> {
        if self.classes.len() >= LIMIT
            || !valid(alias)
            || alias == "ChFunction"
            || archive_class(alias, None).is_some()
            || self.classes.contains_key(alias)
        {
            return None;
        }
        let tag = archive_class(class, None)?.name;
        Law::initial(tag, 1)?;
        self.classes.insert(alias.to_owned(), tag);
        Some(())
    }

    /// Resolve a registered name to its concrete scalar constructor.
    /// Other kinds of archived objects cannot be instantiated here.
    pub fn registered_class(&self, name: &str) -> Option<&'static str> {
        if let Some(&class) = self.classes.get(name) {
            return Some(class);
        }
        let class = archive_class(name, None)?.name;
        Law::initial(class, 1)?;
        Some(class)
    }

    /// Remove only the constructor alias. Previously created objects survive.
    pub fn unregister_class(&mut self, alias: &str) -> bool {
        self.classes.remove(alias).is_some()
    }

    fn vacant(&self, name: &str) -> Option<()> {
        (self.names.len() < LIMIT && valid(name) && !self.names.contains_key(name)).then_some(())
    }

    /// Construct the registered class with Chrono defaults. A new operator
    /// owns two independent constant zero operands and initially adds them.
    pub fn create(&mut self, name: &str, class: &str) -> Option<u32> {
        self.vacant(name)?;
        let id = self.functions.nodes.len() as u32 + 1;
        let class = self.registered_class(class)?;
        let law = Law::initial(class, id)?;
        let depth = if let Law::Operation(_, a, b) = law {
            if b as usize > LIMIT {
                return None;
            }
            for child in [a, b] {
                self.functions.nodes.insert(child, (Law::Constant(0.), 1));
            }
            2
        } else {
            if id as usize > LIMIT {
                return None;
            }
            1
        };
        self.functions.nodes.insert(id, (law, depth));
        self.names.insert(name.into(), id);
        Some(id)
    }

    /// Return the opaque identity of a named function, regardless of alias.
    pub fn identity(&self, name: &str) -> Option<u32> {
        self.names.get(name).copied()
    }

    /// Canonical concrete factory tag of the named function.
    pub fn class(&self, name: &str) -> Option<&'static str> {
        Some(self.functions.nodes.get(&self.identity(name)?)?.0.class())
    }

    /// Obtain a shared identity as the scalar base `ChFunction` or its
    /// concrete class, accepting a registered alias. Unrelated views are
    /// rejected even where an unchecked C++ pointer conversion might succeed.
    pub fn cast(&self, name: &str, target: &str) -> Option<u32> {
        if target != "ChFunction" && self.registered_class(target)? != self.class(name)? {
            return None;
        }
        self.identity(name)
    }

    /// Give an existing function another name. Follow zero-based operand
    /// indices in order. An empty path aliases the source itself.
    pub fn alias(&mut self, name: &str, source: &str, path: &[usize]) -> Option<u32> {
        self.vacant(name)?;
        let mut id = self.identity(source)?;
        for &index in path {
            let Law::Operation(_, a, b) = self.functions.nodes.get(&id)?.0 else {
                return None;
            };
            id = *[a, b].get(index)?;
        }
        self.names.insert(name.into(), id);
        Some(id)
    }

    /// Assemble an operator by its C++ operation name (for example `ADD`
    /// or `FUNCT`). Each operand keeps its original identity.
    pub fn compose(&mut self, name: &str, kind: &str, first: &str, second: &str) -> Option<u32> {
        self.vacant(name)?;
        let a = self.identity(first)?;
        let b = self.identity(second)?;
        let id = self.functions.nodes.len() as u32 + 1;
        let depth = 1 + self.functions.nodes[&a].1.max(self.functions.nodes[&b].1);
        if depth > super::MAX_DEPTH || id as usize > LIMIT {
            return None;
        }
        self.functions
            .nodes
            .insert(id, (Law::Operation(operator(kind)?, a, b), depth));
        self.names.insert(name.into(), id);
        Some(id)
    }

    /// Evaluate value and three Chrono derivatives with bounded graph work.
    pub fn sample(&self, name: &str, t: f64) -> Option<Sample> {
        self.functions.sample(self.identity(name)?, t)
    }

    /// Change a constant through any alias. A type mismatch leaves it unchanged.
    pub fn set_constant(&mut self, name: &str, value: f64) -> Option<()> {
        let id = self.identity(name)?;
        let Law::Constant(c) = &mut self.functions.nodes.get_mut(&id)?.0 else {
            return None;
        };
        *c = value.is_finite().then_some(value)?;
        Some(())
    }

    /// Change a ramp through any alias. Both coefficients must be finite.
    pub fn set_ramp(&mut self, name: &str, intercept: f64, slope: f64) -> Option<()> {
        if !intercept.is_finite() || !slope.is_finite() {
            return None;
        }
        let id = self.identity(name)?;
        let law = &mut self.functions.nodes.get_mut(&id)?.0;
        if !matches!(law, Law::Ramp { .. }) {
            return None;
        }
        *law = Law::Ramp { intercept, slope };
        Some(())
    }

    fn bindings(&self, pairs: &[(u32, &str)]) -> Option<BTreeMap<u32, u32>> {
        if pairs.len() > LIMIT {
            return None;
        }
        let mut map = BTreeMap::new();
        let mut seen = BTreeSet::new();
        for &(external, name) in pairs {
            let id = self.identity(name)?;
            if external == 0 || !seen.insert(id) || map.insert(external, id).is_some() {
                return None;
            }
        }
        Some(map)
    }

    /// Read a shared pointer called `function`. Each binding is
    /// `(external_ID, existing_name)`. Local IDs take precedence when
    /// resolving `_reference_ID`. Unknown or mistyped pointers are errors.
    pub fn load(&mut self, name: &str, text: &str, bindings: &[(u32, &str)]) -> Option<u32> {
        self.vacant(name)?;
        if text.len() > MAX_BYTES {
            return None;
        }
        let mut doc = Object::parse_archive(text)?;
        if !doc.only_keys(&["function"]) {
            return None;
        }
        let root = doc.object_mut("function")?;
        let mut map = Ids {
            external: self.bindings(bindings)?,
            ..Default::default()
        };
        map.resolve(self, root)?;
        let id = self.functions.read(root)?;
        self.names.insert(name.into(), id);
        Some(id)
    }

    /// Emit a standalone or split archive. Each `(external_ID, existing_name)`
    /// binding replaces all occurrences of that object with an external reference.
    pub fn to_json(&self, name: &str, bindings: &[(u32, &str)]) -> Option<String> {
        let mut map = Ids {
            external: self
                .bindings(bindings)?
                .into_iter()
                .map(|(ext, id)| (id, ext))
                .collect(),
            ..Default::default()
        };
        let root = map.write(&self.functions, self.identity(name)?, 2)?;
        let text = Object::archive_record([("function", root)]).to_archive()?;
        (text.len() <= MAX_BYTES).then_some(text)
    }
}

// On input maps document IDs to library identities. Reverse on output.
// Never flatten by cloning a shared subtree at every incoming edge.
#[derive(Default)]
struct Ids {
    external: BTreeMap<u32, u32>,
    local: BTreeMap<u32, u32>,
    versions: BTreeSet<&'static str>,
}

impl Ids {
    fn resolve(&mut self, lib: &FunctionLibrary, node: &mut Object) -> Option<()> {
        let tag = node.string("_type")?;
        let tag = lib.registered_class(tag)?;
        let info = archive_class(tag, None)?;
        let class = info.name;
        for key in ["_external_ID", "_reference_ID"] {
            if node.contains(key) {
                if !node.only_keys(&["_type", key]) {
                    return None;
                }
                let id = node.id(key)?;
                let local = if key == "_reference_ID" {
                    self.local.get(&id)
                } else {
                    None
                };
                let target = local.or_else(|| self.external.get(&id))?;
                *node = Object::archive_reference(class, *target);
                return Some(());
            }
        }
        let raw = node.id("_object_ID")?;
        let id = (lib.functions.nodes.len() + self.local.len() + 1) as u32;
        if raw == 0 || raw > MAX_ID || id as usize > LIMIT || self.local.insert(raw, id).is_some() {
            return None;
        }
        let first = self.versions.is_empty();
        if node.contains("_version_N6chrono10ChFunctionE") != first
            || node.contains(&format!("_version_{class}"))
                != (info.writes_version() && self.versions.insert(class))
        {
            return None;
        }
        self.versions.insert(BASE);
        node.insert_integer("_object_ID", id);
        node.insert_text("_type", class);
        if class == "ChFunctionOperator" {
            for key in OPERANDS {
                self.resolve(lib, node.object_mut(key)?)?;
            }
        }
        Some(())
    }

    fn write(&mut self, functions: &Functions, id: u32, depth: usize) -> Option<Object> {
        if depth > 16 {
            return None;
        }
        let law = &functions.nodes.get(&id)?.0;
        let class = law.class();
        if let Some(&external) = self.external.get(&id) {
            let mut reference = Object::default();
            reference.insert_text("_type", class);
            reference.insert_integer("_external_ID", external);
            return Some(reference);
        }
        if let Some(&previous) = self.local.get(&id) {
            return Some(Object::archive_reference(class, previous));
        }
        let local = 1_000_000_001 + self.local.len() as u32;
        self.local.insert(id, local);
        let mut node = law.payload()?;
        node.insert_text("_type", class);
        node.insert_integer("_object_ID", local);
        node.archive_version_zero(BASE, self.versions.insert(BASE));
        node.archive_version_zero(
            class,
            archive_class(class, None)?.writes_version() && self.versions.insert(class),
        );
        if let Law::Operation(_, a, b) = *law {
            for (key, child) in OPERANDS.into_iter().zip([a, b]) {
                node.insert_object(key, self.write(functions, child, depth + 1)?);
            }
        }
        Some(node)
    }
}

impl Law {
    fn initial(class: &str, id: u32) -> Option<Self> {
        Some(match class {
            "ChFunctionConst" => Self::Constant(0.),
            "ChFunctionRamp" => Self::Ramp {
                intercept: 0.,
                slope: 1.,
            },
            "ChFunctionSine" => Self::Sine {
                amplitude: 1.,
                rate: 0.,
                phase: 0.,
                shift: 0.,
            },
            "ChFunctionPoly" => Self::Polynomial(Box::new([0.])),
            "ChFunctionPoly23" => Self::Poly23 {
                amplitude: 1.,
                start: 0.,
                end: 1.,
            },
            "ChFunctionPoly345" => Self::Poly345 {
                height: 1.,
                width: 1.,
            },
            "ChFunctionConstAcc" => Self::ConstAcc {
                displacement: 1.,
                duration: 1.,
                accel_end: 0.5,
                decel_start: 0.5,
            },
            "ChFunctionCycloidal" => Self::Cycloidal {
                height: 1.,
                width: 1.,
            },
            "ChFunctionOperator" => Self::Operation(Operator::Add, id + 1, id + 2),
            _ => return None,
        })
    }
    fn payload(&self) -> Option<Object> {
        Some(match *self {
            Self::Constant(c) => Object::archive_components([("m_constant", c)]),
            Self::Ramp { intercept, slope } => {
                Object::archive_components([("m_y0", intercept), ("m_ang_coeff", slope)])
            }
            Self::Sine {
                amplitude,
                phase,
                shift,
                rate,
            } => Object::archive_components([
                ("m_ampl", amplitude),
                ("m_phase", phase),
                ("m_shift", shift),
                ("m_angular_rate", rate),
            ]),
            Self::Polynomial(ref coeff) => {
                let mut node = Object::default();
                node.insert_archive_numbers("m_coeffs", coeff);
                node
            }
            Self::Poly23 {
                amplitude,
                start,
                end,
            } => Object::archive_components([
                ("m_ampl", amplitude),
                ("m_x_start", start),
                ("m_x_end", end),
            ]),
            Self::Poly345 { height, width } | Self::Cycloidal { height, width } => {
                Object::archive_components([("m_height", height), ("m_width", width)])
            }
            Self::ConstAcc {
                displacement,
                duration,
                accel_end,
                decel_start,
            } => Object::archive_components([
                ("m_displacement", displacement),
                ("m_duration", duration),
                ("m_accel1_end", accel_end),
                ("m_accel2_start", decel_start),
            ]),
            Self::Operation(op, ..) => {
                let mut node = Object::default();
                node.insert_text(
                    "operation_type",
                    super::OPERATORS.iter().find(|(_, kind)| *kind == op)?.0,
                );
                node
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{super::class_table::Kind, super::FUNCTION_CLASSES, *};

    // The members that a library writes are those of the class table.
    #[test]
    fn a_library_writes_the_members_of_the_class_table() {
        let mut classes = 0;
        for class in FUNCTION_CLASSES {
            let Some(law) = Law::initial(class.name, 1) else {
                continue;
            };
            let payload = law.payload().unwrap();
            let names: Vec<_> = payload.keys().collect();
            let table = class.members.iter().filter(|m| m.1 != Kind::Function);
            let mut table: Vec<_> = table.map(|m| m.0).collect();
            table.sort_unstable();
            assert_eq!(names, table, "{}", class.name);
            let operands = class.members.iter().filter(|m| m.1 == Kind::Function);
            if class.name == "ChFunctionOperator" {
                assert!(operands.map(|m| m.0).eq(OPERANDS));
            }
            let versions = class.own_version == super::super::class_table::OwnVersion::Both;
            let archived = archive_class(class.name, None).unwrap();
            assert_eq!(archived.writes_version(), versions, "{}", class.name);
            classes += 1;
        }
        assert_eq!(classes, 9);
    }
}
