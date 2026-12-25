//! ASCII Medit/GMF, following ChMeshFileLoader::ANCFShellFromGMFFile.
//! Connectivity is one-based in the file. A quadrilateral (a,b,c,d) becomes
//! (a,b,c) and (a,c,d), preserving its winding and material reference.

use super::{Error, MeshData};
use crate::math::Vec3;
use std::str::FromStr;

struct Tokens<'a, I: Iterator<Item = (usize, &'a str)>> {
    words: I,
    line: usize,
}

impl<'a, I: Iterator<Item = (usize, &'a str)>> Tokens<'a, I> {
    fn next(&mut self) -> Option<&'a str> {
        let (line, word) = self.words.next()?;
        self.line = line;
        Some(word)
    }

    fn number<T: FromStr>(&mut self) -> Result<T, Error> {
        self.next()
            .and_then(|word| word.parse().ok())
            .ok_or_else(|| Error::new(self.line, "expected a Medit number"))
    }
}

/// The mesh and its quadrilaterals as the file gives them. With `shells`, only the vertices and the quadrilaterals are
/// kept, each at most that many: a larger count is refused before its records are read.
pub(super) fn parse(
    text: &str,
    shells: Option<usize>,
) -> Result<(MeshData, Vec<[usize; 4]>), Error> {
    let words = text
        .trim_start_matches('\u{feff}')
        .lines()
        .enumerate()
        .flat_map(|(i, line)| {
            let fields = line.split_once('#').map_or(line, |(fields, _)| fields);
            fields.split_whitespace().map(move |word| (i + 1, word))
        });
    let mut input = Tokens { words, line: 1 };
    if input.next() != Some("MeshVersionFormatted") || !(1..=4).contains(&input.number::<usize>()?)
    {
        return Err(Error::new(input.line, "expected Medit mesh version 1 to 4"));
    }
    if input.next() != Some("Dimension") {
        return Err(Error::new(input.line, "missing Medit dimension"));
    }
    let dimension: usize = input.number()?;
    if dimension != 2 && dimension != 3 {
        return Err(Error::new(input.line, "expected dimension 2 or 3"));
    }
    let mut mesh = MeshData::default();
    let mut quads = Vec::new();
    while let Some(section) = input.next() {
        if section == "End" {
            if input.next().is_some() {
                return Err(Error::new(input.line, "unexpected data after End"));
            }
            break;
        }
        let (kind, width) = match section {
            "Vertices" if mesh.points.is_empty() => ("vertex", dimension),
            "Vertices" => return Err(Error::new(input.line, "duplicate Vertices section")),
            "Edges" => ("edge", 2),
            "Triangles" => ("triangle", 3),
            "Quadrilaterals" => ("quadrilateral", 4),
            "Tetrahedra" if dimension == 3 => ("tetrahedron", 4),
            _ => return Err(Error::new(input.line, "unsupported Medit section")),
        };
        let count: usize = input.number()?;
        // Each record has at least width+1 tokens. Never reserve space based
        // on a declared count. Grow only as actual records are consumed.
        if count > text.len() / (width + 1) || (section == "Vertices" && count == 0) {
            return Err(Error::new(input.line, "invalid Medit record count"));
        }
        let held = match section {
            "Vertices" => 0,
            "Quadrilaterals" => quads.len(),
            _ => usize::MAX,
        };
        if shells.is_some_and(|most| held < usize::MAX && count > most - held) {
            return Err(Error::new(
                input.line,
                "too many vertices or quadrilaterals",
            ));
        }
        for _ in 0..count {
            let mut nodes = [0; 4];
            let ids = if section == "Vertices" {
                let x = input.number()?;
                let y = input.number()?;
                let z = if dimension == 3 { input.number()? } else { 0. };
                let point = Vec3::new(x, y, z);
                if !point.is_finite() {
                    return Err(Error::new(input.line, "nonfinite vertex coordinate"));
                }
                nodes[0] = mesh.points.len();
                mesh.points.push(point);
                &nodes[..1]
            } else {
                for i in 0..width {
                    let id: usize = input.number()?;
                    if id == 0 || id > mesh.points.len() || nodes[..i].contains(&(id - 1)) {
                        return Err(Error::new(input.line, "invalid Medit vertex index"));
                    }
                    nodes[i] = id - 1;
                }
                let [a, b, c, d] = nodes;
                match section {
                    "Quadrilaterals" if shells.is_some() => quads.push(nodes),
                    _ if shells.is_some() => {}
                    "Triangles" => mesh.triangles.push([a, b, c]),
                    "Quadrilaterals" => {
                        mesh.triangles.extend([[a, b, c], [a, c, d]]);
                        quads.push(nodes);
                    }
                    "Tetrahedra" => mesh.tetrahedra.push(nodes),
                    _ => {} // Edges contribute only to boundary node sets.
                }
                &nodes[..width]
            };
            let label: i64 = input.number()?;
            if shells.is_some() {
                continue;
            }
            mesh.sets
                .entry(format!("{kind}:{label}"))
                .or_default()
                .extend_from_slice(ids);
        }
    }
    if mesh.points.is_empty() {
        return Err(Error::new(input.line, "missing Medit vertices"));
    }
    Ok((mesh, quads))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plate_preserves_boundary_sets_and_quad_winding() {
        let mesh = MeshData::medit(include_str!("../../../data/fea/Plate.mesh")).unwrap();
        assert_eq!(mesh.points.len(), 22);
        assert_eq!(mesh.triangles.len(), 20);
        assert_eq!(&mesh.triangles[..2], &[[1, 0, 13], [1, 13, 4]]);
        assert_eq!(mesh.sets["vertex:4"], [0]);
        assert_eq!(mesh.sets["edge:3"], [0, 1]);
        assert_eq!(mesh.sets["edge:6"].len(), 11);
        assert_eq!(mesh.sets["quadrilateral:1"].len(), 22);
        for &[a, b, c] in &mesh.triangles {
            let p = mesh.points[a];
            assert!((mesh.points[b] - p).cross(mesh.points[c] - p).z > 0.);
        }
    }

    #[test]
    fn torus_is_a_closed_triangulation() {
        let mesh = MeshData::medit(include_str!("../../../data/fea/Torus.mesh")).unwrap();
        assert_eq!(mesh.points.len(), 900);
        assert_eq!(mesh.triangles.len(), 1800);
        let mut edges = std::collections::BTreeMap::new();
        for &[a, b, c] in &mesh.triangles {
            for (i, j) in [(a, b), (b, c), (c, a)] {
                *edges.entry((i.min(j), i.max(j))).or_insert(0) += 1;
            }
        }
        assert_eq!(edges.len(), 2700);
        assert!(edges.values().all(|&n| n == 2));
    }

    #[test]
    fn triangles_and_tetrahedra_have_distinct_node_sets() {
        let text = "MeshVersionFormatted 2\nDimension 3\nVertices 4\n0 0 0 0\n1 0 0 0\n0 1 0 0\n0 0 1 0\n# boundary\nTriangles 1\n1 3 2 2\nTetrahedra 1\n1 2 3 4 2\nEnd";
        let mesh = MeshData::medit(text).unwrap();
        assert_eq!(mesh.tetrahedra, [[0, 1, 2, 3]]);
        assert_eq!(mesh.triangles, [[0, 2, 1]]);
        assert_eq!(mesh.sets["triangle:2"], [0, 1, 2]);
        assert_eq!(mesh.sets["tetrahedron:2"], [0, 1, 2, 3]);
    }

    #[test]
    fn rejects_untrusted_counts_bad_edges_and_truncated_records() {
        let header = "MeshVersionFormatted 1\nDimension 2\nVertices 2\n0 0 1\n1 0 1\n";
        for tail in [
            "Edges 1\n0 2 1",
            "Edges 1\n1 3 1",
            "Edges 1\n1 1 1",
            "Edges 18446744073709551615",
            "Triangles -1",
            "Edges 1\n1 2",
            "End extra",
        ] {
            assert!(parse(&format!("{header}{tail}"), None).is_err());
        }
    }
}
