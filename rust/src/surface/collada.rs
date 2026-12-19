//! Static COLLADA triangle scenes. Only local geometry references are resolved.
use super::{TriangleMesh, Vec3};
use crate::xml::{parse_data, Node};
use std::collections::BTreeMap;
use transform::Transform;

mod mesh;
mod transform;

fn one<'a>(parent: &'a Node, name: &str) -> Result<&'a Node, String> {
    let mut nodes = parent.children.iter().filter(|child| child.name == name);
    let node = nodes
        .next()
        .ok_or_else(|| format!("missing {name} in {}", parent.name))?;
    if nodes.next().is_some() {
        return Err(format!("duplicate {name} in {}", parent.name));
    }
    Ok(node)
}

fn attr<'a>(node: &'a Node, key: &str) -> Result<&'a str, String> {
    node.attr(key)
        .filter(|v| !v.is_empty())
        .ok_or_else(|| format!("missing {key} on {}", node.name))
}

fn reference<'a>(node: &'a Node, key: &str) -> Result<&'a str, String> {
    attr(node, key)?
        .strip_prefix('#')
        .filter(|id| !id.is_empty())
        .ok_or_else(|| format!("expected local {key} on {}", node.name))
}

struct Geometry<'a> {
    source: &'a Node,
    parsed: Option<TriangleMesh>,
}

#[derive(Default)]
struct Scene<'a> {
    library: BTreeMap<&'a str, Geometry<'a>>,
    vertices: Vec<Vec3>,
    faces: Vec<[usize; 3]>,
}

impl Scene<'_> {
    fn instance(&mut self, id: &str, transform: Transform) -> Result<(), String> {
        let geometry = self
            .library
            .get_mut(id)
            .ok_or_else(|| format!("unknown geometry {id}"))?;
        let mesh = match &mut geometry.parsed {
            Some(mesh) => mesh,
            slot => slot.insert(mesh::parse(one(geometry.source, "mesh")?)?),
        };
        let offset = self.vertices.len();
        // Instance references may expand a small input many times.
        if offset + mesh.vertices().len() > 250_000
            || self.faces.len() + mesh.faces().len() > 250_000
        {
            return Err("COLLADA scene exceeds 250000 vertices or triangles".into());
        }
        self.vertices
            .extend(mesh.vertices().iter().map(|&p| transform.point(p)));
        let mirrored = transform.mirrored();
        self.faces.extend(mesh.faces().iter().map(|&face| {
            let mut indices = face.map(|index| index + offset);
            if mirrored {
                indices.swap(1, 2);
            }
            indices
        }));
        Ok(())
    }

    fn visit(&mut self, parent: &Node, world: Transform) -> Result<(), String> {
        for node in &parent.children {
            match node.name.as_str() {
                "node" => self.visit(node, world.node(node)?)?,
                "instance_geometry" => self.instance(reference(node, "url")?, world)?,
                "instance_node" | "instance_controller" => {
                    return Err(format!("unsupported COLLADA {}", node.name))
                }
                _ => {}
            }
        }
        Ok(())
    }
}

impl TriangleMesh {
    /// Read a static COLLADA scene with indexed triangle meshes. Positions
    /// are returned in metres with Z up. Applies nested node transforms and
    /// preserves winding under reflections. Textures and materials are ignored.
    /// Without a scene, import each geometry once in library order.
    pub fn from_collada(text: &str) -> Result<Self, String> {
        let root = parse_data(text)?;
        if root.name != "COLLADA" {
            return Err("expected COLLADA root".into());
        }
        let transform = Transform::asset(&root)?;
        let mut scene = Scene::default();
        let mut ids = Vec::new();
        for library in root
            .children
            .iter()
            .filter(|n| n.name == "library_geometries")
        {
            for source in library.children.iter().filter(|n| n.name == "geometry") {
                let id = attr(source, "id")?;
                if scene
                    .library
                    .insert(
                        id,
                        Geometry {
                            source,
                            parsed: None,
                        },
                    )
                    .is_some()
                {
                    return Err(format!("duplicate geometry {id}"));
                }
                ids.push(id);
            }
        }
        if root.children.iter().any(|n| n.name == "scene") {
            let active = one(one(&root, "scene")?, "instance_visual_scene")?;
            let id = reference(active, "url")?;
            let mut scenes = root
                .children
                .iter()
                .filter(|n| n.name == "library_visual_scenes")
                .flat_map(|n| &n.children)
                .filter(|n| n.name == "visual_scene" && n.attr("id") == Some(id));
            let visual = scenes.next().ok_or("missing referenced visual scene")?;
            if scenes.next().is_some() {
                return Err("ambiguous visual scene".into());
            }
            scene.visit(visual, transform)?;
        } else {
            for id in ids {
                scene.instance(id, transform)?;
            }
        }
        Self::new(scene.vertices, scene.faces).map_err(|e| e.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const LIBRARY: &str = r##"<library_geometries>
    <geometry id="part"><mesh>
    <source id="src"><float_array id="arr" count="9">0 0 0 1 0 0 0 1 0</float_array>
    <technique_common><accessor source="#arr" count="3" stride="3"/></technique_common></source>
    <vertices id="v"><input semantic="POSITION" source="#src"/></vertices>
    <triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
    </mesh></geometry></library_geometries>"##;
    fn scene(nodes: &str) -> String {
        format!(
            r##"<COLLADA><asset><up_axis>Z_UP</up_axis></asset>{LIBRARY}
        <library_visual_scenes>
          <visual_scene id="unused"><node><instance_geometry url="#unknown"/></node></visual_scene>
          <visual_scene id="main">{nodes}</visual_scene>
        </library_visual_scenes><scene><instance_visual_scene url="#main"/></scene></COLLADA>"##
        )
    }

    #[test]
    fn selected_scene_nested_and_mirrored_instances() {
        let text = scene(
            r##"<node><translate>1 2 3</translate><instance_geometry url="#part"/>
          <node><scale>-2 3 1</scale><instance_geometry url="#part"/></node></node>"##,
        );
        let mesh = TriangleMesh::from_collada(&text).unwrap();
        assert_eq!(mesh.faces(), &[[0, 1, 2], [3, 5, 4]]);
        assert_eq!(mesh.vertices()[4], Vec3::new(-1., 2., 3.));
        assert_eq!(mesh.vertices()[5], Vec3::new(1., 5., 3.));
        assert_eq!(mesh.area(), 3.5);
    }

    #[test]
    fn without_scene_import_library_once() {
        let mesh = TriangleMesh::from_collada(&format!("<COLLADA>{LIBRARY}</COLLADA>")).unwrap();
        assert_eq!(mesh.vertices(), &[Vec3::ZERO, Vec3::X, Vec3::Z]);
    }

    #[test]
    fn invalid_references_and_external_data_fail() {
        for node in [
            r##"<instance_geometry url="#other"/>"##,
            r#"<instance_geometry url="other.dae#part"/>"#,
            r##"<instance_node url="#ref"/>"##,
            r##"<instance_controller url="#skin"/>"##,
        ] {
            assert!(TriangleMesh::from_collada(&scene(&format!("<node>{node}</node>"))).is_err());
        }
        assert!(
            TriangleMesh::from_collada(&format!("<COLLADA>{LIBRARY}{LIBRARY}</COLLADA>")).is_err()
        );
        assert!(TriangleMesh::from_collada(&format!(
            "<!DOCTYPE COLLADA><COLLADA>{LIBRARY}</COLLADA>"
        ))
        .is_err());
    }
}
