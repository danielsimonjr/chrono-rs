//! TetGen node and element tables. Follows ChMeshFileLoader::FromTetGenFile
//! with sparse node IDs and support for attributes and boundary markers.

use super::{Error, MeshData};
use crate::math::Vec3;
use std::collections::{HashMap, HashSet};
use std::str::{FromStr, SplitWhitespace};

fn records(text: &str) -> impl Iterator<Item = (usize, SplitWhitespace<'_>)> {
    text.lines().enumerate().filter_map(|(i, line)| {
        let data = line.split_once('#').map_or(line, |(data, _)| data).trim();
        (!data.is_empty()).then(|| (i + 1, data.split_whitespace()))
    })
}

fn read<T: FromStr>(
    fields: &mut SplitWhitespace<'_>,
    line: usize,
    reason: &'static str,
) -> Result<T, Error> {
    fields
        .next()
        .and_then(|s| s.parse().ok())
        .ok_or_else(|| Error::new(line, reason))
}

fn number(fields: &mut SplitWhitespace<'_>, line: usize) -> Result<f64, Error> {
    let value: f64 = read(fields, line, "expected a numeric TetGen field")?;
    if !value.is_finite() {
        return Err(Error::new(line, "nonfinite TetGen field"));
    }
    Ok(value)
}

fn finish(fields: &mut SplitWhitespace<'_>, line: usize) -> Result<(), Error> {
    if fields.next().is_some() {
        return Err(Error::new(line, "unexpected extra TetGen fields"));
    }
    Ok(())
}

pub(super) fn parse(nodes: &str, elements: &str) -> Result<MeshData, Error> {
    let mut rows = records(nodes);
    let (header, mut fields) = rows
        .next()
        .ok_or_else(|| Error::new(1, "missing .node header"))?;
    let count: usize = read(&mut fields, header, "invalid node count")?;
    let dimension: u32 = read(&mut fields, header, "invalid node dimension")?;
    let attributes: usize = read(&mut fields, header, "invalid node attribute count")?;
    let markers: u32 = read(&mut fields, header, "invalid marker flag")?;
    finish(&mut fields, header)?;
    if dimension != 3 || markers > 1 || count < 4 {
        return Err(Error::new(
            header,
            "expected at least four 3D nodes and zero or one marker column",
        ));
    }

    // Grow only for records actually present. File counts and external IDs
    // never determine an allocation size.
    let mut mesh = MeshData::default();
    let mut ids = HashMap::new();
    for (line, mut fields) in rows {
        let index = mesh.points.len();
        if index >= count {
            return Err(Error::new(line, "too many .node records"));
        }
        let id: u32 = read(&mut fields, line, "invalid node ID")?;
        if ids.insert(id, index).is_some() {
            return Err(Error::new(line, "duplicate node ID"));
        }
        let point = Vec3::new(
            number(&mut fields, line)?,
            number(&mut fields, line)?,
            number(&mut fields, line)?,
        );
        for _ in 0..attributes {
            number(&mut fields, line)?;
        }
        if markers == 1 {
            let marker: i32 = read(&mut fields, line, "invalid node boundary marker")?;
            if marker != 0 {
                mesh.sets
                    .entry(format!("marker_{marker}"))
                    .or_default()
                    .push(index);
            }
        }
        finish(&mut fields, line)?;
        mesh.points.push(point);
    }
    if mesh.points.len() != count {
        return Err(Error::new(header, "fewer .node records than declared"));
    }

    let mut rows = records(elements);
    let (header, mut fields) = rows
        .next()
        .ok_or_else(|| Error::new(1, "missing .ele header"))?;
    let count: usize = read(&mut fields, header, "invalid element count")?;
    let corners: u32 = read(&mut fields, header, "invalid element order")?;
    let attributes: usize = read(&mut fields, header, "invalid element attribute count")?;
    finish(&mut fields, header)?;
    if count == 0 || corners != 4 {
        return Err(Error::new(header, "expected four-node tetrahedra"));
    }
    let mut seen = HashSet::new();
    for (line, mut fields) in rows {
        if mesh.tetrahedra.len() >= count {
            return Err(Error::new(line, "too many .ele records"));
        }
        let id: u32 = read(&mut fields, line, "invalid element ID")?;
        if !seen.insert(id) {
            return Err(Error::new(line, "duplicate element ID"));
        }
        let mut vertices = [0; 4];
        for vertex in &mut vertices {
            let node: u32 = read(&mut fields, line, "invalid element node ID")?;
            *vertex = *ids
                .get(&node)
                .ok_or_else(|| Error::new(line, "unknown element node ID"))?;
        }
        for _ in 0..attributes {
            number(&mut fields, line)?;
        }
        finish(&mut fields, line)?;
        // ChMeshFileLoader swaps the second and third TetGen vertices.
        vertices.swap(1, 2);
        mesh.tetrahedra.push(vertices);
    }
    if mesh.tetrahedra.len() != count {
        return Err(Error::new(header, "fewer .ele records than declared"));
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    const NODES: &str = "4 3 0 0\n0 0 0 0\n1 1 0 0\n2 0 1 0\n3 0 0 1";
    const ELEMENTS: &str = "1 4 0\n0 0 1 2 3";

    #[test]
    fn chrono_beam_connectivity_and_volume() {
        let mesh = parse(
            include_str!("../../../data/fea/beam.node"),
            include_str!("../../../data/fea/beam.ele"),
        )
        .unwrap();
        assert_eq!(mesh.points.len(), 208);
        assert_eq!(mesh.tetrahedra.len(), 450);
        assert_eq!(mesh.tetrahedra[0], [0, 2, 52, 1]);
        assert_eq!(mesh.tetrahedra[449], [206, 205, 154, 155]);
        let volume: f64 = mesh
            .tetrahedra
            .iter()
            .map(|tet| {
                let [a, b, c, d] = tet.map(|i| mesh.points[i]);
                (b - a).dot((c - a).cross(d - a)).abs() / 6.
            })
            .sum();
        assert!((volume - 0.12 * 1.0 * 0.04).abs() < 1e-14);
    }

    #[test]
    fn arbitrary_ids_attributes_and_markers() {
        let nodes=" # comment\r\n 4 3 1 1\n4294967295 0 0 0 1.2 8 # origin\n0 1 0 0 0 0\n42 0 1 0 3e-2 8\n9 0 0 1 4 -1";
        let elements = "1 4 2\n4294967295 0 9 42 4294967295 10 -3.5 # region";
        let mesh = parse(nodes, elements).unwrap();
        assert_eq!(mesh.points, [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]);
        assert_eq!(mesh.tetrahedra, [[1, 2, 3, 0]]);
        assert_eq!(mesh.sets["marker_8"], [0, 2]);
        assert_eq!(mesh.sets["marker_-1"], [3]);
        assert_eq!(mesh.sets.len(), 2);
    }

    #[test]
    fn invalid_counts_ids_and_fields() {
        for nodes in [
            "",
            "4294967295 3 0 0",
            "4 2 0 0",
            "4 3 0 2",
            "4 3 0 0\n0 0 0 0\n0 1 0 0\n2 0 1 0\n3 0 0 1",
            "4 3 0 0\n0 0 0 NaN\n1 1 0 0\n2 0 1 0\n3 0 0 1",
            "4 3 0 0\n4294967296 0 0 0\n1 1 0 0\n2 0 1 0\n3 0 0 1",
        ] {
            assert!(parse(nodes, ELEMENTS).is_err());
        }
        for elements in [
            "",
            "4294967295 4 0",
            "1 10 0\n0 0 1 2 3",
            "1 4 0\n0 0 1 2 4",
            "2 4 0\n0 0 1 2 3\n0 3 2 1 0",
            "1 4 0\n0 0 1 2 3\n1 3 2 1 0",
            "1 4 4294967295\n0 0 1 2 3",
            "1 4 0\n0 0 1 2 3 4",
        ] {
            assert!(parse(NODES, elements).is_err());
        }
    }
}
