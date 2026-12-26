//! URDF collision geometry in link coordinates.
use super::{child, number, origin, required, vector, xml::Node, Result};
use crate::math::{Frame, Vec3};

pub(super) const MAX_MESH_SAMPLES: usize = 250_000;

#[derive(Clone, Debug, PartialEq)]
pub struct Collider {
    /// Pose of the geometry center relative to the link frame.
    pub origin: Frame,
    pub shape: Shape,
}

/// Dimensions in metres.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    Sphere {
        radius: f64,
    },
    /// Full side lengths along local X, Y and Z.
    Box {
        size: Vec3,
    },
    /// Axis along local Z.
    Cylinder {
        radius: f64,
        length: f64,
    },
    /// URDF parsing records the reference without loading external assets.
    Mesh {
        filename: String,
        /// Component-wise factors in mesh coordinates, including reflections.
        scale: Vec3,
        /// Unique, unscaled vertices. Empty until the mesh is supplied.
        vertices: Vec<Vec3>,
    },
    /// Unhandled geometry.
    Unsupported,
}

pub(super) fn validate_scale(scale: Vec3) -> Result<()> {
    if !scale.is_finite() || scale.x == 0. || scale.y == 0. || scale.z == 0. {
        return Err("mesh scale requires three finite, nonzero components".into());
    }
    Ok(())
}

fn shape(node: &Node) -> Result<Shape> {
    let dimension = |key| {
        let value = number(required(node, key)?)?;
        if value <= 0. {
            return Err(format!("{} {key} must be positive", node.name));
        }
        Ok(value)
    };
    Ok(match node.name.as_str() {
        "sphere" => Shape::Sphere {
            radius: dimension("radius")?,
        },
        "box" => {
            let size = vector(required(node, "size")?)?;
            if size.x <= 0. || size.y <= 0. || size.z <= 0. {
                return Err("box side lengths must be positive".into());
            }
            Shape::Box { size }
        }
        "cylinder" => Shape::Cylinder {
            radius: dimension("radius")?,
            length: dimension("length")?,
        },
        "mesh" => {
            let filename = required(node, "filename")?.to_owned();
            let scale = node
                .attr("scale")
                .map(vector)
                .transpose()?
                .unwrap_or(Vec3::new(1., 1., 1.));
            validate_scale(scale)?;
            Shape::Mesh {
                filename,
                scale,
                vertices: Vec::new(),
            }
        }
        _ => Shape::Unsupported,
    })
}

/// The pose and the shape of every `collision` or `visual` element of a link, with the element.
pub(super) fn shapes<'a>(link: &'a Node, key: &str) -> Result<Vec<(Frame, Shape, &'a Node)>> {
    let mut read = Vec::new();
    for node in link.children.iter().filter(|n| n.name == key) {
        let geometry = child(node, "geometry")?.ok_or_else(|| format!("missing {key} geometry"))?;
        let [primitive] = geometry.children.as_slice() else {
            return Err(format!("{key} geometry must contain exactly one shape"));
        };
        read.push((origin(node)?, shape(primitive)?, node));
    }
    Ok(read)
}

pub(super) fn parse(link: &Node) -> Result<Vec<Collider>> {
    Ok(shapes(link, "collision")?
        .into_iter()
        .map(|(origin, shape, _)| Collider { origin, shape })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::urdf::xml;

    #[test]
    fn colliders_preserve_order_and_local_frames() {
        let node = xml::parse(
            r#"<link name="body">
            <visual><geometry><box size="5 5 5"/></geometry></visual>
            <collision><geometry><sphere radius=".25"/></geometry></collision>
            <collision><origin xyz="1 2 3" rpy="0 1.5707963267948966 0"/>
              <geometry><cylinder radius=".1" length="2"/></geometry></collision>
            <collision><geometry><mesh filename="package://body.stl"/></geometry></collision>
            <collision><geometry><box size="3 2 1"/></geometry></collision>
        </link>"#,
        )
        .unwrap();
        let shapes = parse(&node).unwrap();
        assert_eq!(shapes.len(), 4);
        assert_eq!(shapes[0].origin, Frame::IDENTITY);
        assert_eq!(shapes[0].shape, Shape::Sphere { radius: 0.25 });
        assert_eq!(shapes[1].origin.position, Vec3::new(1., 2., 3.));
        assert!((shapes[1].origin.rotation.rotate(Vec3::Z) - Vec3::X).norm() < 1e-12);
        assert_eq!(
            shapes[1].shape,
            Shape::Cylinder {
                radius: 0.1,
                length: 2.
            }
        );
        assert_eq!(
            shapes[2].shape,
            Shape::Mesh {
                filename: "package://body.stl".into(),
                scale: Vec3::new(1., 1., 1.),
                vertices: vec![],
            }
        );
        assert_eq!(
            shapes[3].shape,
            Shape::Box {
                size: Vec3::new(3., 2., 1.)
            }
        );
    }

    #[test]
    fn mesh_preserves_signed_scale_and_unknown_shapes_stay_unsupported() {
        let mesh = xml::parse("<mesh filename='arm.obj' scale='-2 1 .5'/>").unwrap();
        assert_eq!(
            shape(&mesh).unwrap(),
            Shape::Mesh {
                filename: "arm.obj".into(),
                scale: Vec3::new(-2., 1., 0.5),
                vertices: vec![],
            }
        );
        assert_eq!(
            shape(&xml::parse("<plane/>").unwrap()).unwrap(),
            Shape::Unsupported
        );
    }

    #[test]
    fn rejects_invalid_geometry_and_origins() {
        for contents in [
            "",
            "<geometry/>",
            "<geometry><mesh/><sphere radius='1'/></geometry>",
            "<geometry><mesh/></geometry><geometry><mesh/></geometry>",
            "<geometry><sphere radius='0'/></geometry>",
            "<geometry><sphere radius='NaN'/></geometry>",
            "<geometry><box size='1 -1 2'/></geometry>",
            "<geometry><box size='1 2'/></geometry>",
            "<geometry><cylinder length='1'/></geometry>",
            "<geometry><cylinder radius='1' length='-2'/></geometry>",
            "<geometry><mesh/></geometry>",
            "<geometry><mesh filename='  '/></geometry>",
            "<geometry><mesh filename='a' scale='1 0 1'/></geometry>",
            "<geometry><mesh filename='a' scale='1 1 NaN'/></geometry>",
            "<geometry><mesh filename='a' scale='1 1'/></geometry>",
            "<origin xyz='0 inf 0'/><geometry><mesh filename='a'/></geometry>",
        ] {
            let node =
                xml::parse(&format!("<link><collision>{contents}</collision></link>")).unwrap();
            assert!(parse(&node).is_err(), "{contents}");
        }
    }
}
