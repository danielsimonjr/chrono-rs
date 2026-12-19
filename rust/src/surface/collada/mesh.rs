//! Indexed COLLADA triangles. Preserve the position indices across materials.
use super::{attr, one, reference, Node};
use crate::{math::Vec3, surface::TriangleMesh};
use std::collections::BTreeMap;

const LIMIT: usize = 250_000;

fn index(s: &str) -> Result<usize, String> {
    s.parse()
        .map_err(|_| "invalid COLLADA count or index".into())
}

fn count(node: &Node) -> Result<usize, String> {
    index(attr(node, "count")?)
}

fn positions(source: &Node) -> Result<Vec<Vec3>, String> {
    let array = one(source, "float_array")?;
    let access = one(one(source, "technique_common")?, "accessor")?;
    if reference(access, "source")? != attr(array, "id")? {
        return Err("invalid COLLADA position array reference".into());
    }
    let n = count(access)?;
    let stride = index(access.attr("stride").unwrap_or("1"))?;
    let offset = index(access.attr("offset").unwrap_or("0"))?;
    if n == 0 || n > LIMIT || stride < 3 {
        return Err("invalid COLLADA position count or stride".into());
    }

    // Unnamed params consume a field without exposing a coordinate.
    let mut axes = [None; 3];
    let mut width = 0;
    for param in access.children.iter().filter(|c| c.name == "param") {
        if attr(param, "type")? != "float" {
            return Err("invalid COLLADA position parameter type".into());
        }
        if let Some(axis) = ["X", "Y", "Z"]
            .iter()
            .position(|&a| param.attr("name") == Some(a))
        {
            if axes[axis].replace(width).is_some() {
                return Err("duplicate COLLADA position parameter".into());
            }
        }
        width += 1;
    }
    let [x, y, z] = match axes {
        [Some(x), Some(y), Some(z)] if width <= stride => [x, y, z],
        [None, None, None] if width == 0 => [0, 1, 2],
        _ => return Err("invalid COLLADA position parameters".into()),
    };
    let size = count(array)?;
    let end = (n - 1)
        .checked_mul(stride)
        .and_then(|v| v.checked_add(offset))
        .and_then(|v| v.checked_add(width.max(3)))
        .ok_or("COLLADA accessor overflow")?;
    if end > size {
        return Err("COLLADA accessor outside float array".into());
    }
    // Allocate only for the values actually present in the input.
    let values = array
        .text
        .split_whitespace()
        .map(|s| {
            s.parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .ok_or("invalid COLLADA coordinate")
        })
        .collect::<Result<Vec<_>, _>>()?;
    if values.len() != size {
        return Err("incorrect COLLADA float array count".into());
    }
    Ok((0..n)
        .map(|i| {
            let row = &values[offset + i * stride..];
            Vec3::new(row[x], row[y], row[z])
        })
        .collect())
}

pub(super) fn parse(mesh: &Node) -> Result<TriangleMesh, String> {
    let mut sources = BTreeMap::new();
    for node in &mesh.children {
        match node.name.as_str() {
            "source" => {
                if sources.insert(attr(node, "id")?, node).is_some() {
                    return Err("duplicate COLLADA source".into());
                }
            }
            "vertices" | "triangles" | "extra" => (),
            _ => return Err(format!("unsupported COLLADA mesh element {}", node.name)),
        }
    }
    let vertices = one(mesh, "vertices")?;
    let id = attr(vertices, "id")?;
    let resolve = |input: &Node| {
        sources
            .get(reference(input, "source")?)
            .copied()
            .ok_or_else(|| "unknown COLLADA mesh source".to_owned())
    };
    let mut position = None;
    for input in vertices.children.iter().filter(|c| c.name == "input") {
        if attr(input, "semantic")? == "POSITION" && position.replace(resolve(input)?).is_some() {
            return Err("duplicate COLLADA POSITION input".into());
        }
    }
    let points = positions(position.ok_or("missing COLLADA POSITION input")?)?;
    let mut faces = Vec::new();
    for group in mesh.children.iter().filter(|c| c.name == "triangles") {
        let n = count(group)?;
        if n > LIMIT - faces.len() {
            return Err("too many COLLADA triangles".into());
        }
        // Inputs can share offsets, and the offsets need not be contiguous.
        let mut bounds = BTreeMap::new();
        let mut vertex = None;
        for input in group.children.iter().filter(|c| c.name == "input") {
            let offset = index(attr(input, "offset")?)?;
            let bound = if attr(input, "semantic")? == "VERTEX" {
                if reference(input, "source")? != id || vertex.replace(offset).is_some() {
                    return Err("invalid COLLADA VERTEX input".into());
                }
                points.len()
            } else {
                let source = resolve(input)?;
                count(one(one(source, "technique_common")?, "accessor")?)?
            };
            let limit = bounds.entry(offset).or_insert(bound);
            *limit = (*limit).min(bound);
        }
        let vertex = vertex.ok_or("missing COLLADA VERTEX input")?;
        let stride = bounds
            .keys()
            .next_back()
            .unwrap()
            .checked_add(1)
            .ok_or("COLLADA index stride overflow")?;
        let mut indices = one(group, "p")?.text.split_whitespace();
        for _ in 0..n {
            let mut face = [0; 3];
            for corner in &mut face {
                for field in 0..stride {
                    let value = index(indices.next().ok_or("missing COLLADA triangle index")?)?;
                    if bounds.get(&field).is_some_and(|&limit| value >= limit) {
                        return Err("COLLADA triangle index out of bounds".into());
                    }
                    if field == vertex {
                        *corner = value;
                    }
                }
            }
            faces.push(face);
        }
        if indices.next().is_some() {
            return Err("extra COLLADA triangle indices".into());
        }
    }
    TriangleMesh::new(points, faces).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::xml::parse_data;

    const MESH: &str = r##"<mesh>
        <source id="coords">
          <float_array id="arr" count="17">9 0 9 0 0 0 9 1 0 0 9 1 1 0 9 0 1</float_array>
          <technique_common><accessor source="#arr" offset="1" stride="4" count="4">
            <param name="Z" type="float"/><param type="float"/>
            <param name="X" type="float"/><param name="Y" type="float"/>
          </accessor></technique_common>
        </source>
        <vertices id="verts"><input semantic="POSITION" source="#coords"/></vertices>
        <triangles count="1">
          <input semantic="VERTEX" source="#verts" offset="1"/>
          <input semantic="NORMAL" source="#coords" offset="0"/>
          <p>3 0 3 1 3 2</p>
        </triangles>
        <triangles count="1">
          <input semantic="VERTEX" source="#verts" offset="0"/>
          <p>0 2 3</p>
        </triangles>
    </mesh>"##;

    #[test]
    fn strided_positions_and_interleaved_groups() {
        let mesh = parse(&parse_data(MESH).unwrap()).unwrap();
        assert_eq!(
            mesh.vertices(),
            &[Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y, Vec3::Y]
        );
        assert_eq!(mesh.faces(), &[[0, 1, 2], [0, 2, 3]]);
        assert_eq!(mesh.area(), 1.);
    }

    #[test]
    fn rejects_bad_topology_references_counts_and_indices() {
        for (from, to) in [
            ("</mesh>", "<polylist/></mesh>"),
            ("#coords", "#absent"),
            ("#verts", "#coords"),
            ("#arr", "#absent"),
            ("POSITION", "NORMAL"),
            ("VERTEX", "COLOR"),
            ("count=\"17\"", "count=\"18\""),
            ("count=\"4\"", "count=\"250001\""),
            ("count=\"1\"", "count=\"250001\""),
            ("stride=\"4\"", "stride=\"18446744073709551615\""),
            ("offset=\"1\"", "offset=\"18446744073709551615\""),
            ("9 0 9", "9 NaN 9"),
            ("3 0 3 1", "4 0 3 1"),
            ("0 2 3</p>", "0 2 4</p>"),
            ("0 2 3</p>", "0 2 2</p>"),
            ("0 2 3</p>", "0 2</p>"),
            ("0 2 3</p>", "0 2 3 1</p>"),
        ] {
            let node = parse_data(&MESH.replace(from, to)).unwrap();
            assert!(parse(&node).is_err(), "{from} -> {to}");
        }
    }
}
