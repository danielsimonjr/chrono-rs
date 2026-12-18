//! Single-part Abaqus mesh import, following ChMeshFileLoader::FromAbaqusFile
//! in src/chrono/fea/ChMeshFileLoader.cpp. Node labels precede references.
//! Ten-node tetrahedra use only the four corner positions for linear elements.

use super::{Error, MeshData};
use crate::math::Vec3;
use std::collections::{HashMap, HashSet};

enum Section {
    Other,
    Nodes(Option<String>),
    Elements(usize),
    Set(String, bool),
    Instance,
}

fn parameter<'a>(header: &'a str, key: &str) -> Option<&'a str> {
    header.split(',').skip(1).find_map(|field| {
        let (name, value) = field.split_once('=')?;
        (name.trim() == key).then(|| value.trim())
    })
}

fn label(field: &str, line: usize) -> Result<u32, Error> {
    field
        .parse::<u32>()
        .ok()
        .filter(|&n| n > 0)
        .ok_or_else(|| Error::new(line, "expected a positive integer label"))
}

fn coordinate(field: Option<&str>, line: usize) -> Result<f64, Error> {
    let error = || Error::new(line, "expected a finite node coordinate");
    let text = field.ok_or_else(error)?;
    let value = if text.contains(['D', 'd']) {
        text.replace(['D', 'd'], "E").parse::<f64>()
    } else {
        text.parse()
    };
    value.ok().filter(|x| x.is_finite()).ok_or_else(error)
}

pub(super) fn parse(text: &str) -> Result<MeshData, Error> {
    let mut mesh = MeshData::default();
    // External labels can be sparse. Memory is driven by actual records.
    let mut nodes = HashMap::new();
    let mut elements = HashSet::new();
    let mut section = Section::Other;
    let mut pending = Vec::with_capacity(10);
    let mut element_line = 0;
    let mut seen_part = false;
    let mut seen_instance = false;
    // Bound total expansion even when many short GENERATE records refer to
    // the same large pool of labels.
    let mut generated_budget = text.len();
    for (index, raw) in text.lines().enumerate() {
        let line = index + 1;
        let row = raw.trim();
        if row.is_empty() || row.starts_with("**") {
            continue;
        }
        if row.starts_with('*') {
            if !pending.is_empty() {
                return Err(Error::new(element_line, "unfinished tetrahedron"));
            }
            let header = row.to_ascii_uppercase();
            let name = parameter(&header, "NSET");
            if name == Some("") {
                return Err(Error::new(line, "missing node set name"));
            }
            section = match header.split(',').next().unwrap().trim() {
                "*PART" => {
                    if seen_part {
                        return Err(Error::new(line, "multiple parts are unsupported"));
                    }
                    seen_part = true;
                    Section::Other
                }
                "*INSTANCE" => {
                    if seen_instance {
                        return Err(Error::new(line, "multiple instances are unsupported"));
                    }
                    seen_instance = true;
                    Section::Instance
                }
                "*NODE" => {
                    if parameter(&header, "SYSTEM").is_some_and(|s| s != "R") {
                        return Err(Error::new(line, "expected rectangular coordinates"));
                    }
                    Section::Nodes(name.map(str::to_owned))
                }
                "*ELEMENT" => Section::Elements(match parameter(&header, "TYPE") {
                    Some("C3D4" | "DC3D4") => 4,
                    Some("C3D10" | "DC3D10") => 10,
                    _ => {
                        return Err(Error::new(
                            line,
                            "unsupported or missing tetrahedral element type",
                        ))
                    }
                }),
                "*NSET" => {
                    let name = name.ok_or_else(|| Error::new(line, "missing node set name"))?;
                    if parameter(&header, "ELSET").is_some() {
                        return Err(Error::new(
                            line,
                            "element-derived node sets are unsupported",
                        ));
                    }
                    let generate = header.split(',').any(|v| v.trim() == "GENERATE");
                    Section::Set(name.to_owned(), generate)
                }
                "*SYSTEM" | "*INCLUDE" => {
                    return Err(Error::new(
                        line,
                        "unsupported coordinate system or file inclusion",
                    ))
                }
                _ => Section::Other,
            };
            if let Section::Nodes(Some(name)) | Section::Set(name, _) = &section {
                mesh.sets.entry(name.clone()).or_default();
            }
            continue;
        }

        let mut fields = row
            .strip_suffix(',')
            .unwrap_or(row)
            .split(',')
            .map(str::trim);
        let lookup = |id: u32| {
            nodes
                .get(&id)
                .copied()
                .ok_or_else(|| Error::new(line, "undefined node label"))
        };
        match &section {
            Section::Other => continue,
            Section::Instance => {
                return Err(Error::new(line, "instance transforms are unsupported"))
            }
            Section::Nodes(set) => {
                let id = label(fields.next().unwrap(), line)?;
                let p = Vec3::new(
                    coordinate(fields.next(), line)?,
                    coordinate(fields.next(), line)?,
                    coordinate(fields.next(), line)?,
                );
                if fields.next().is_some() {
                    return Err(Error::new(line, "unexpected extra node fields"));
                }
                let index = mesh.points.len();
                if nodes.insert(id, index).is_some() {
                    return Err(Error::new(line, "duplicate node label"));
                }
                if let Some(name) = set {
                    mesh.sets.get_mut(name).unwrap().push(index);
                }
                mesh.points.push(p);
            }
            Section::Elements(count) => {
                if pending.is_empty() {
                    element_line = line;
                    let id = label(fields.next().unwrap(), line)?;
                    if !elements.insert(id) {
                        return Err(Error::new(line, "duplicate element label"));
                    }
                }
                for field in fields {
                    if pending.len() == *count {
                        return Err(Error::new(line, "too many tetrahedron nodes"));
                    }
                    let index = lookup(label(field, line)?)?;
                    if pending.contains(&index) {
                        return Err(Error::new(line, "repeated tetrahedron node"));
                    }
                    pending.push(index);
                }
                if pending.len() == *count {
                    mesh.tetrahedra
                        .push([pending[0], pending[1], pending[2], pending[3]]);
                    pending.clear();
                } else if pending.is_empty() || !row.ends_with(',') {
                    return Err(Error::new(line, "too few tetrahedron nodes"));
                }
            }
            Section::Set(name, generate) => {
                let set = mesh.sets.get_mut(name).unwrap();
                if *generate {
                    let start = label(fields.next().unwrap(), line)?;
                    let end = label(fields.next().unwrap_or(""), line)?;
                    let step = label(fields.next().unwrap_or("1"), line)?;
                    if fields.next().is_some() || end < start || (end - start) % step != 0 {
                        return Err(Error::new(line, "invalid node set range"));
                    }
                    let count = ((end - start) / step + 1) as usize;
                    if count > nodes.len() || count > generated_budget {
                        return Err(Error::new(line, "oversized node set range"));
                    }
                    generated_budget -= count;
                    for id in (start..=end).step_by(step as usize) {
                        set.push(lookup(id)?);
                    }
                } else {
                    for field in fields {
                        set.push(lookup(label(field, line)?)?);
                    }
                }
            }
        }
    }
    if !pending.is_empty() {
        return Err(Error::new(element_line, "unfinished tetrahedron"));
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    const NODES: &str = "*Node, nset = All\n30,0,1,0\n10,0,0,0\n** comment\n20,1D0,0,0\n40,0,0,1\n";

    #[test]
    fn sparse_labels_case_insensitive_sets_and_generation() {
        for kind in ["c3d4", "dc3D4"] {
            let inp = format!(
                "{NODES}*eLeMent, elset=solid, type = {kind}\n4294967295,10,20,30,40\n\
                *Nset, nset=Face, generate\n10,30,10\n*NSET, NSET=face\n30,10,\n"
            );
            let mesh = MeshData::abaqus(&inp).unwrap();
            assert_eq!(mesh.points, [Vec3::Y, Vec3::ZERO, Vec3::X, Vec3::Z]);
            assert_eq!(mesh.tetrahedra, [[1, 2, 0, 3]]);
            assert_eq!(mesh.sets["ALL"], [0, 1, 2, 3]);
            assert_eq!(mesh.sets["FACE"], [0, 1, 2]);
        }
    }

    #[test]
    fn continued_quadratic_connectivity_is_linearized() {
        let text=format!("{NODES}50,0.5,0,0\n60,0.5,0.5,0\n70,0,0.5,0\n80,0,0,0.5\n90,0.5,0,0.5\n100,0,0.5,0.5\n\
            *Element, Type=DC3D10\n1,10,20,30,40,50,\n60,70,80,90,100\n*NSET,NSET=Edge\n10,20,50\n");
        let mesh = MeshData::abaqus(&text).unwrap();
        assert_eq!(mesh.points.len(), 4);
        assert_eq!(mesh.tetrahedra, [[1, 2, 0, 3]]);
        assert_eq!(mesh.sets["EDGE"], [1, 2]);
        assert!(parse(&text.replace("90,100", "90,101")).is_err());
    }

    #[test]
    fn hmmwv_lugged_tire() {
        let mesh = MeshData::abaqus(include_str!(
            "../../../data/vehicle/hmmwv/tire/HMMWV_lugged_coarse.inp"
        ))
        .unwrap();
        assert_eq!(mesh.points.len(), 3548);
        assert_eq!(mesh.tetrahedra.len(), 11171);
        assert_eq!(mesh.sets["NSET1"].len(), 3548);
        assert_eq!(mesh.sets["BC_INT"].len(), 291);
        assert_eq!(mesh.sets["BC_CONN"].len(), 39);
    }

    #[test]
    fn malformed_records_and_unbounded_ranges() {
        for tail in [
            "30,1,1,1",
            "0,1,1,1",
            "1,0,0,NaN",
            "1,0,0",
            "*Part\n*End Part\n*PART",
            "*Element, Type=C3D8",
            "*Element,Type=C3D4\n1,10,20,30,99",
            "*Element,Type=C3D4\n1,10,20,30,40,50",
            "*Element,Type=C3D4\n1,10,20,30,40\n1,10,20,30,40",
            "*Element,Type=C3D10\n1,10,20,30,40,",
            "*NSET,NSET=x,generate\n1,4294967295,1",
            "*NSET,NSET=x,generate\n10,20,0",
            "*NSET,NSET=x,generate\n30,10,10",
            "*NSET,NSET=x,generate\n10,20,3",
            "*NSET,NSET=x\n20,500",
        ] {
            let error = parse(&format!("{NODES}{tail}")).unwrap_err();
            assert!(error.line >= 7, "{tail}");
        }
    }
}
