//! `modelDescription.xml` in the layout of `FmuComponentBase::ExportModelDescription`
//! (rapidxml, tab indentation) and its reader.
use super::{
    Causality, Description, Initial, Type, Unit, Variability, Variable, Version, MAX_TEXT,
    MAX_UNITS, MAX_VARIABLES,
};
use crate::xml::{self, Node};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write,
};

const BASE: [&str; 8] = ["kg", "m", "s", "A", "K", "mol", "cd", "rad"];

fn escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            c => out.push(c),
        }
    }
    out
}

fn element(out: &mut String, depth: usize, name: &str, attrs: &[(&str, String)], close: bool) {
    out.push_str(&"\t".repeat(depth));
    out.push('<');
    out.push_str(name);
    for (k, v) in attrs {
        let _ = write!(out, " {k}=\"{}\"", escape(v));
    }
    out.push_str(if close { "/>\n" } else { ">\n" });
}

fn end(out: &mut String, depth: usize, name: &str) {
    let _ = writeln!(out, "{}</{name}>", "\t".repeat(depth));
}

fn refs(list: &[u32]) -> String {
    list.iter().map(|r| format!("{r} ")).collect()
}

pub(super) fn xml(d: &Description) -> String {
    let fmi2 = d.version == Version::Fmi2;
    let mut out = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    let mut root = vec![
        (
            "xmlns:xsi",
            "http://www.w3.org/2001/XMLSchema-instance".to_owned(),
        ),
        ("fmiVersion", if fmi2 { "2.0" } else { "3.0" }.to_owned()),
        ("modelName", d.model_name.clone()),
        (
            if fmi2 { "guid" } else { "instantiationToken" },
            d.token.clone(),
        ),
        ("generationTool", "rapidxml".to_owned()),
        ("variableNamingConvention", "structured".to_owned()),
    ];
    if fmi2 {
        root.push(("numberOfEventIndicators", "0".to_owned()));
    }
    element(&mut out, 0, "fmiModelDescription", &root, false);
    let f = || "false".to_owned();
    if d.cosimulation {
        element(
            &mut out,
            1,
            "CoSimulation",
            &[
                ("modelIdentifier", d.model_name.clone()),
                ("canHandleVariableCommunicationStepSize", "true".to_owned()),
                ("canInterpolateInputs", "true".to_owned()),
                ("maxOutputDerivativeOrder", "1".to_owned()),
                ("canGetAndSetFMUstate", f()),
                ("canSerializeFMUstate", f()),
                ("providesDirectionalDerivative", f()),
            ],
            true,
        );
    }
    if d.model_exchange {
        element(
            &mut out,
            1,
            "ModelExchange",
            &[
                ("modelIdentifier", d.model_name.clone()),
                ("needsExecutionTool", f()),
                ("completedIntegratorStepNotNeeded", f()),
                ("canBeInstantiatedOnlyOncePerProcess", f()),
                ("canNotUseMemoryManagementFunctions", f()),
                ("canGetAndSetFMUstate", f()),
                ("canSerializeFMUstate", f()),
                ("providesDirectionalDerivative", f()),
            ],
            true,
        );
    }
    element(&mut out, 1, "UnitDefinitions", &[], false);
    for (name, u) in &d.units {
        element(&mut out, 2, "Unit", &[("name", name.clone())], false);
        let base: Vec<(&str, String)> = BASE
            .iter()
            .zip(u.exponents)
            .filter(|(_, e)| *e != 0)
            .map(|(k, e)| (*k, e.to_string()))
            .collect();
        element(&mut out, 3, "BaseUnit", &base, true);
        end(&mut out, 2, "Unit");
    }
    end(&mut out, 1, "UnitDefinitions");
    element(
        &mut out,
        1,
        "DefaultExperiment",
        &[
            ("startTime", "0.000000".into()),
            ("stopTime", "0.000000".into()),
        ],
        true,
    );
    element(&mut out, 1, "ModelVariables", &[], false);
    for (i, v) in d.variables.iter().enumerate() {
        let ty = v.ty.name(d.version).unwrap_or("Unknown");
        let unit = (v.ty == Type::Float64 || v.ty == Type::Float32) && !v.unit.is_empty();
        if fmi2 {
            let _ = writeln!(out, "\t\t<!--Index: {}-->", i + 1);
            let mut attrs = vec![
                ("name", v.name.clone()),
                ("valueReference", v.value_reference.to_string()),
            ];
            if !v.description.is_empty() {
                attrs.push(("description", v.description.clone()));
            }
            if v.causality != Causality::Local {
                attrs.push(("causality", v.causality.name().to_owned()));
            }
            if v.variability != Variability::Continuous {
                attrs.push(("variability", v.variability.name().to_owned()));
            }
            if v.initial != Initial::None {
                attrs.push(("initial", v.initial.name().to_owned()));
            }
            element(&mut out, 2, "ScalarVariable", &attrs, false);
            let mut inner = Vec::new();
            if unit {
                inner.push(("unit", v.unit.clone()));
            }
            if let Some(s) = &v.start {
                inner.push(("start", s.clone()));
            }
            if let Some(r) = v.derivative {
                inner.push(("derivative", r.to_string()));
            }
            element(&mut out, 3, ty, &inner, true);
            end(&mut out, 2, "ScalarVariable");
        } else {
            let mut attrs = vec![
                ("name", v.name.clone()),
                ("valueReference", v.value_reference.to_string()),
                ("causality", v.causality.name().to_owned()),
                ("variability", v.variability.name().to_owned()),
            ];
            if v.initial != Initial::None {
                attrs.push(("initial", v.initial.name().to_owned()));
            }
            if unit {
                attrs.push(("unit", v.unit.clone()));
            }
            if let Some(s) = &v.start {
                attrs.push(("start", s.clone()));
            }
            if let Some(r) = v.derivative {
                attrs.push(("derivative", r.to_string()));
            }
            if !v.description.is_empty() {
                attrs.push(("description", v.description.clone()));
            }
            element(&mut out, 2, ty, &attrs, true);
        }
    }
    end(&mut out, 1, "ModelVariables");
    element(&mut out, 1, "ModelStructure", &[], false);
    if fmi2 {
        let groups = [
            (
                "Outputs",
                d.outputs.iter().map(|o| (*o, None)).collect::<Vec<_>>(),
            ),
            (
                "Derivatives",
                d.derivatives
                    .iter()
                    .map(|(r, l)| (*r, Some(refs(l))))
                    .collect(),
            ),
            (
                "InitialUnknowns",
                d.initial_unknowns
                    .iter()
                    .map(|(r, l)| (*r, Some(refs(l))))
                    .collect(),
            ),
        ];
        for (group, items) in groups {
            if items.is_empty() {
                continue;
            }
            element(&mut out, 2, group, &[], false);
            for (r, deps) in items {
                let mut attrs = vec![("index", r.to_string())];
                if let Some(l) = deps {
                    attrs.push(("dependencies", l));
                }
                element(&mut out, 3, "Unknown", &attrs, true);
            }
            end(&mut out, 2, group);
        }
    } else {
        for o in &d.outputs {
            element(
                &mut out,
                2,
                "Output",
                &[("valueReference", o.to_string())],
                true,
            );
        }
        for (name, set) in [
            ("ContinuousStateDerivative", &d.derivatives),
            ("InitialUnknown", &d.initial_unknowns),
        ] {
            for (r, l) in set {
                element(
                    &mut out,
                    2,
                    name,
                    &[("valueReference", r.to_string()), ("dependencies", refs(l))],
                    true,
                );
            }
        }
    }
    end(&mut out, 1, "ModelStructure");
    end(&mut out, 0, "fmiModelDescription");
    out
}

fn number<T: std::str::FromStr>(text: Option<&str>, what: &str) -> Result<T, String> {
    text.ok_or_else(|| format!("missing {what}"))?
        .trim()
        .parse()
        .map_err(|_| format!("invalid {what}"))
}

fn list(text: Option<&str>) -> Result<Vec<u32>, String> {
    text.unwrap_or("")
        .split_ascii_whitespace()
        .map(|t| t.parse().map_err(|_| "invalid dependency list".to_owned()))
        .collect()
}

pub(super) fn parse(text: &str) -> Result<Description, String> {
    if text.len() > MAX_TEXT {
        return Err("model description too large".into());
    }
    let root = xml::parse(text)?;
    if root.name != "fmiModelDescription" {
        return Err("not an FMI model description".into());
    }
    let version = match root.attr("fmiVersion") {
        Some("2.0") => Version::Fmi2,
        Some(v) if v.starts_with("3.") => Version::Fmi3,
        _ => return Err("unsupported fmiVersion".into()),
    };
    let fmi2 = version == Version::Fmi2;
    let child = |name: &str| root.children.iter().find(|c| c.name == name);
    let token = root
        .attr(if fmi2 { "guid" } else { "instantiationToken" })
        .unwrap_or("")
        .to_owned();
    let mut units = BTreeMap::new();
    for u in child("UnitDefinitions")
        .map(|n| &n.children[..])
        .unwrap_or(&[])
    {
        if units.len() >= MAX_UNITS {
            return Err("too many units".into());
        }
        let name = u.attr("name").ok_or("unit without name")?.to_owned();
        let mut exponents = [0; 8];
        if let Some(b) = u.children.iter().find(|c| c.name == "BaseUnit") {
            for (k, e) in BASE.iter().zip(exponents.iter_mut()) {
                if let Some(v) = b.attr(k) {
                    *e = number(Some(v), "unit exponent")?;
                }
            }
        }
        units.insert(name, Unit { exponents });
    }
    let mut variables = Vec::new();
    for v in child("ModelVariables")
        .map(|n| &n.children[..])
        .unwrap_or(&[])
    {
        if variables.len() >= MAX_VARIABLES {
            return Err("too many variables".into());
        }
        variables.push(variable(version, v)?);
    }
    let count = variables.len() as u32;
    // One lookup per reference: a dependency list may hold millions of references.
    let references: BTreeSet<u32> = variables.iter().map(|v| v.value_reference).collect();
    let known = |r: u32| -> bool {
        if fmi2 {
            (1..=count).contains(&r)
        } else {
            references.contains(&r)
        }
    };
    let mut outputs = Vec::new();
    let mut derivatives = Vec::new();
    let mut initial_unknowns = Vec::new();
    let structure = child("ModelStructure");
    let entries: Vec<(&str, &Node)> = match structure {
        None => Vec::new(),
        Some(s) if fmi2 => s
            .children
            .iter()
            .flat_map(|g| {
                g.children
                    .iter()
                    .filter(|u| u.name == "Unknown")
                    .map(move |u| (g.name.as_str(), u))
            })
            .collect(),
        Some(s) => s.children.iter().map(|c| (c.name.as_str(), c)).collect(),
    };
    let key = if fmi2 { "index" } else { "valueReference" };
    for (group, node) in entries {
        let r: u32 = number(node.attr(key), "model structure reference")?;
        let deps = list(node.attr("dependencies"))?;
        if !known(r) || deps.iter().any(|d| !known(*d)) {
            return Err("model structure refers to a missing variable".into());
        }
        match group {
            "Outputs" | "Output" => outputs.push(r),
            "Derivatives" | "ContinuousStateDerivative" => derivatives.push((r, deps)),
            "InitialUnknowns" | "InitialUnknown" => initial_unknowns.push((r, deps)),
            _ => {}
        }
    }
    if variables
        .iter()
        .any(|v| v.derivative.is_some_and(|d| !known(d)))
    {
        return Err("derivative of a missing variable".into());
    }
    derivatives.sort_by_key(|(r, _)| *r);
    initial_unknowns.sort_by_key(|(r, _)| *r);
    let cosimulation = child("CoSimulation").is_some();
    let model_exchange = child("ModelExchange").is_some();
    Ok(Description {
        version,
        model_name: root.attr("modelName").unwrap_or("").to_owned(),
        token,
        cosimulation,
        model_exchange,
        units,
        variables,
        outputs,
        derivatives,
        initial_unknowns,
    })
}

fn variable(version: Version, node: &Node) -> Result<Variable, String> {
    let (ty_node, ty) = match version {
        Version::Fmi2 => {
            if node.name != "ScalarVariable" {
                return Err(format!("unexpected element {}", node.name));
            }
            let [c] = &node.children[..] else {
                return Err("ScalarVariable needs one type element".into());
            };
            (
                c,
                Type::parse(version, &c.name)
                    .ok_or_else(|| format!("unsupported type {}", c.name))?,
            )
        }
        Version::Fmi3 => (
            node,
            Type::parse(version, &node.name)
                .ok_or_else(|| format!("unsupported type {}", node.name))?,
        ),
    };
    let causality = match node.attr("causality") {
        Some(c) => Causality::parse(c).ok_or("invalid causality")?,
        None => Causality::Local,
    };
    let variability = match node.attr("variability") {
        Some(v) => Variability::parse(v).ok_or("invalid variability")?,
        None if version == Version::Fmi3 && !matches!(ty, Type::Float32 | Type::Float64) => {
            Variability::Discrete
        }
        None => Variability::Continuous,
    };
    let initial = match node.attr("initial") {
        Some(i) => Initial::parse(i)
            .filter(|i| *i != Initial::None)
            .ok_or("invalid initial")?,
        None => Initial::None,
    };
    if version == Version::Fmi2 && causality == Causality::StructuralParameter {
        return Err("invalid causality".into());
    }
    let start = match ty_node.attr("start") {
        Some(s) => Some(s.to_owned()),
        // FMI 3 strings and binaries hold their start in child elements.
        None => ty_node
            .children
            .iter()
            .find(|c| c.name == "Start")
            .and_then(|c| c.attr("value"))
            .map(str::to_owned),
    };
    Ok(Variable {
        name: node
            .attr("name")
            .filter(|n| !n.is_empty())
            .ok_or("variable without name")?
            .to_owned(),
        value_reference: number(node.attr("valueReference"), "valueReference")?,
        ty,
        causality,
        variability,
        initial,
        unit: ty_node.attr("unit").unwrap_or("").to_owned(),
        description: node.attr("description").unwrap_or("").to_owned(),
        start,
        derivative: ty_node
            .attr("derivative")
            .map(|d| number(Some(d), "derivative"))
            .transpose()?,
    })
}
