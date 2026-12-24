//! Indexed STL import following ChTriangleMeshConnected::LoadSTLMesh.
use super::{Triangle, TriangleMesh, Vec3};
use std::collections::BTreeMap;

impl TriangleMesh {
    /// Parse binary or ASCII STL. Exact position matches share an index,
    /// including signed zeros. Face winding determines normals. The file's
    /// normals and per-facet binary attributes are not retained.
    pub fn from_stl(bytes: &[u8]) -> Result<Self, String> {
        Builder::read(bytes)?.finish()
    }
}

pub(super) fn triangles(bytes: &[u8]) -> Option<Vec<Triangle>> {
    let mesh = Builder::read(bytes).ok()?;
    Some(
        mesh.faces
            .into_iter()
            .map(|face| Triangle(face.map(|i| mesh.vertices[i])))
            .collect(),
    )
}

pub(super) fn indexed(triangles: &[Triangle]) -> Option<TriangleMesh> {
    let mut mesh = Builder::default();
    for t in triangles {
        mesh.facet(Vec3::ZERO, t.0).ok()?;
    }
    mesh.finish().ok()
}

impl Builder {
    fn read(bytes: &[u8]) -> Result<Self, String> {
        let mut mesh = Builder::default();
        // "solid" is legal in a binary header. Check the declared number
        // of fixed-length facet records before attempting text decoding.
        if let Some(count) = bytes.get(80..84) {
            let count = u32::from_le_bytes(count.try_into().unwrap()) as usize;
            if count.checked_mul(50) == Some(bytes.len() - 84) {
                for record in bytes[84..].as_chunks::<50>().0 {
                    let mut fields = record[..48].as_chunks::<4>().0.iter();
                    let mut scalar = || f32::from_le_bytes(*fields.next().unwrap()) as f64;
                    let mut point = || Vec3::new(scalar(), scalar(), scalar());
                    mesh.facet(point(), [point(), point(), point()])?;
                }
                return Ok(mesh);
            }
        }
        let text =
            std::str::from_utf8(bytes).map_err(|_| "invalid STL encoding or binary length")?;
        if text.contains('\0') {
            return Err("invalid STL text or binary length".into());
        }
        mesh.ascii(text)?;
        Ok(mesh)
    }
}

#[derive(Default)]
struct Builder {
    ids: BTreeMap<[u64; 3], usize>,
    vertices: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
}

impl Builder {
    fn facet(&mut self, normal: Vec3, points: [Vec3; 3]) -> Result<(), String> {
        if !normal.is_finite() || points.iter().any(|p| !p.is_finite()) {
            return Err(format!("nonfinite STL facet {}", self.faces.len()));
        }
        let face = points.map(|p| {
            let key = [p.x, p.y, p.z].map(|v| if v == 0. { 0 } else { v.to_bits() });
            *self.ids.entry(key).or_insert_with(|| {
                self.vertices.push(p);
                self.vertices.len() - 1
            })
        });
        self.faces.push(face);
        Ok(())
    }

    fn finish(self) -> Result<TriangleMesh, String> {
        TriangleMesh::new(self.vertices, self.faces).map_err(|e| e.to_string())
    }

    fn ascii(&mut self, text: &str) -> Result<(), String> {
        let mut lines = text.lines().map(str::trim).filter(|s| !s.is_empty());
        while let Some(header) = lines.next() {
            if header.split_whitespace().next() != Some("solid") {
                return Err("expected STL solid header".into());
            }
            let mut closed = false;
            let mut words = lines
                .by_ref()
                .map_while(|line| {
                    if line.split_whitespace().next() == Some("endsolid") {
                        closed = true;
                        None
                    } else {
                        Some(line.split_whitespace())
                    }
                })
                .flatten();
            while let Some(keyword) = words.next() {
                if keyword != "facet" {
                    return Err("expected STL facet".into());
                }
                expect(&mut words, "normal")?;
                let normal = point(&mut words)?;
                expect(&mut words, "outer")?;
                expect(&mut words, "loop")?;
                let mut vertices = [Vec3::ZERO; 3];
                for vertex in &mut vertices {
                    expect(&mut words, "vertex")?;
                    *vertex = point(&mut words)?;
                }
                expect(&mut words, "endloop")?;
                expect(&mut words, "endfacet")?;
                self.facet(normal, vertices)?;
            }
            if !closed {
                return Err("missing STL endsolid".into());
            }
        }
        Ok(())
    }
}

fn expect<'a>(words: &mut impl Iterator<Item = &'a str>, keyword: &str) -> Result<(), String> {
    if words.next() != Some(keyword) {
        return Err(format!("expected STL {keyword}"));
    }
    Ok(())
}

fn point<'a>(words: &mut impl Iterator<Item = &'a str>) -> Result<Vec3, String> {
    let mut next = || {
        words
            .next()
            .and_then(|s| s.parse().ok())
            .ok_or("invalid STL coordinate")
    };
    Ok(Vec3::new(next()?, next()?, next()?))
}

#[cfg(test)]
mod tests {
    use super::*;

    const SLED: &[u8] = include_bytes!("../../../data/robot/robosimian/stl/robosim_sled_coll.stl");
    const ASCII: &str = "solid square surface
        facet normal 0 0 1
            outer loop
              vertex 0 0 0
              vertex 1 0 0
              vertex 1 1 0
            endloop
        endfacet
        facet normal 0 0 1 outer loop
          vertex -0 0 0 vertex 1 1 0 vertex 0 1 0
        endloop endfacet
        endsolid square surface";

    #[test]
    fn indexed_sled_with_ambiguous_binary_header() {
        let mesh = TriangleMesh::from_stl(SLED).unwrap();
        assert_eq!(mesh.faces().len(), 1238);
        assert_eq!(mesh.vertices().len(), 621);
        assert!(mesh.is_closed());
        let mut bytes = SLED.to_vec();
        bytes[..5].copy_from_slice(b"solid");
        let renamed = TriangleMesh::from_stl(&bytes).unwrap();
        assert_eq!(mesh.vertices(), renamed.vertices());
        assert_eq!(mesh.faces(), renamed.faces());
    }

    #[test]
    fn ascii_shared_edge_and_winding() {
        let mesh = TriangleMesh::from_stl(ASCII.as_bytes()).unwrap();
        assert_eq!(mesh.faces(), &[[0, 1, 2], [0, 2, 3]]);
        assert_eq!(mesh.area(), 1.);
        assert_eq!(mesh.face_normals(), [Vec3::Z; 2]);
    }

    #[test]
    fn rejects_incorrect_binary_lengths_and_invalid_floats() {
        assert!(TriangleMesh::from_stl(&SLED[..SLED.len() - 1]).is_err());
        let mut bytes = SLED.to_vec();
        bytes.push(0);
        assert!(TriangleMesh::from_stl(&bytes).is_err());
        bytes.pop();
        bytes[96..100].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(TriangleMesh::from_stl(&bytes).is_err());
        bytes[80..84].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(TriangleMesh::from_stl(&bytes).is_err());
    }

    #[test]
    fn rejects_malformed_or_degenerate_ascii() {
        for text in [
            "solid\nendsolid".to_owned(),
            ASCII.replace("endsolid", "end"),
            ASCII.replace("endloop", ""),
            ASCII.replace("vertex 1 0 0", "vertex 0 0 0"),
            ASCII.replace("vertex 1 0 0", "vertex NaN 0 0"),
            ASCII.replace("vertex 1 0 0", "vertex 1 1"),
            ASCII.replace("normal", "orientation"),
        ] {
            assert!(TriangleMesh::from_stl(text.as_bytes()).is_err(), "{text}");
        }
    }
}
