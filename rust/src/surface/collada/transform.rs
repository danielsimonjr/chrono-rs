//! Affine COLLADA transforms. Basis vectors are columns, points are column vectors.
use super::Node;
use crate::math::{Quat, Vec3};

#[derive(Clone, Copy, Debug)]
pub(super) struct Transform {
    columns: [Vec3; 3],
    offset: Vec3,
}

fn unique<'a>(parent: &'a Node, name: &str) -> Result<Option<&'a Node>, String> {
    let mut matching = parent.children.iter().filter(|n| n.name == name);
    let first = matching.next();
    if matching.next().is_some() {
        return Err(format!("duplicate COLLADA {name}"));
    }
    Ok(first)
}

fn values<const N: usize>(node: &Node) -> Result<[f64; N], String> {
    let invalid = || format!("expected {N} finite values in COLLADA {}", node.name);
    let mut fields = node.text.split_whitespace();
    let mut result = [0.; N];
    for value in &mut result {
        *value = fields
            .next()
            .and_then(|s| s.parse::<f64>().ok())
            .filter(|x| x.is_finite())
            .ok_or_else(invalid)?;
    }
    if fields.next().is_some() || !node.children.is_empty() {
        return Err(invalid());
    }
    Ok(result)
}

impl Transform {
    const IDENTITY: Self = Self {
        columns: [Vec3::X, Vec3::Y, Vec3::Z],
        offset: Vec3::ZERO,
    };

    /// Convert authoring coordinates to metres with world +Z up.
    pub(super) fn asset(root: &Node) -> Result<Self, String> {
        let (axis, unit) = match unique(root, "asset")? {
            Some(asset) => (unique(asset, "up_axis")?, unique(asset, "unit")?),
            None => (None, None),
        };
        let meter = unit
            .and_then(|n| n.attr("meter"))
            .unwrap_or("1")
            .trim()
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite() && *v > 0.)
            .ok_or("invalid COLLADA unit meter")?;
        let columns = match axis.map_or("Y_UP", |n| n.text.trim()) {
            "Y_UP" => [Vec3::X, Vec3::Z, -Vec3::Y],
            "X_UP" => [Vec3::Z, Vec3::Y, -Vec3::X],
            "Z_UP" => Self::IDENTITY.columns,
            _ => return Err("invalid COLLADA up_axis".into()),
        };
        Self {
            columns: columns.map(|v| v * meter),
            offset: Vec3::ZERO,
        }
        .checked()
    }

    pub(super) fn node(mut self, node: &Node) -> Result<Self, String> {
        for child in &node.children {
            let local = match child.name.as_str() {
                "translate" => {
                    let [x, y, z] = values(child)?;
                    Self {
                        offset: Vec3::new(x, y, z),
                        ..Self::IDENTITY
                    }
                }
                "scale" => {
                    let [x, y, z] = values(child)?;
                    Self {
                        columns: [Vec3::X * x, Vec3::Y * y, Vec3::Z * z],
                        ..Self::IDENTITY
                    }
                }
                "rotate" => {
                    let [x, y, z, degrees] = values(child)?;
                    let axis = Vec3::new(x, y, z);
                    if axis.norm() < f64::MIN_POSITIVE {
                        return Err("invalid COLLADA rotation axis".into());
                    }
                    let q = Quat::from_axis_angle(axis, degrees.to_radians());
                    Self {
                        columns: Self::IDENTITY.columns.map(|v| q.rotate(v)),
                        ..Self::IDENTITY
                    }
                }
                "matrix" => {
                    let m: [f64; 16] = values(child)?;
                    // XML lists complete rows. Gather the three basis columns
                    // and the translation from the fourth column.
                    if m[12..] != [0., 0., 0., 1.] {
                        return Err("expected affine COLLADA matrix".into());
                    }
                    let column = |i: usize| Vec3::new(m[i], m[i + 4], m[i + 8]);
                    Self {
                        columns: [column(0), column(1), column(2)],
                        offset: column(3),
                    }
                    .checked()?
                }
                "skew" | "lookat" => return Err(format!("unsupported COLLADA {}", child.name)),
                _ => continue,
            };
            // Postmultiply in XML order, including the inherited parent transform.
            self = Self {
                columns: local.columns.map(|v| self.vector(v)),
                offset: self.point(local.offset),
            }
            .checked()?;
        }
        Ok(self)
    }

    fn vector(self, v: Vec3) -> Vec3 {
        let [x, y, z] = self.columns;
        x * v.x + y * v.y + z * v.z
    }

    pub(super) fn point(self, point: Vec3) -> Vec3 {
        self.offset + self.vector(point)
    }

    // Positive column rescaling avoids determinant overflow or underflow
    // without changing handedness, even for disparate authoring units.
    fn orientation(self) -> f64 {
        let [a, b, c] = self
            .columns
            .map(|v| v / v.x.abs().max(v.y.abs()).max(v.z.abs()));
        a.dot(b.cross(c))
    }

    fn checked(self) -> Result<Self, String> {
        if !self.offset.is_finite()
            || self
                .columns
                .iter()
                .any(|v| !v.is_finite() || *v == Vec3::ZERO)
            || self.orientation().abs() <= 16. * f64::EPSILON
        {
            return Err("nonfinite or singular COLLADA transform".into());
        }
        Ok(self)
    }

    pub(super) fn mirrored(self) -> bool {
        self.orientation() < 0.
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::xml::parse_data;

    fn node(text: &str) -> Node {
        parse_data(&format!("<node>{text}</node>")).unwrap()
    }

    #[test]
    fn asset_axis_and_unit_transform_translation_as_well_as_points() {
        let p = Vec3::new(1., 2., 3.);
        for (axis, expected) in [
            ("Y_UP", Vec3::new(1., -3., 2.)),
            ("X_UP", Vec3::new(-3., 2., 1.)),
            ("Z_UP", p),
        ] {
            let root = parse_data(&format!("<COLLADA><asset><unit meter='0.001'/><up_axis> {axis} </up_axis></asset></COLLADA>")).unwrap();
            let t = Transform::asset(&root)
                .unwrap()
                .node(&node("<translate>1 2 3</translate>"))
                .unwrap();
            assert!(!t.mirrored());
            assert!((t.point(p) - expected * 0.002).norm() < 1e-14);
        }
        let default = Transform::asset(&parse_data("<COLLADA/>").unwrap()).unwrap();
        assert_eq!(default.point(p), Vec3::new(1., -3., 2.));
    }

    #[test]
    fn postmultiplication_and_nested_mirrors() {
        let parent = Transform::IDENTITY
            .node(&node(
                "<translate>1 2 3</translate><rotate>0 0 4 90</rotate><scale>-2 3 4</scale>",
            ))
            .unwrap();
        assert!(parent.mirrored());
        assert!((parent.point(Vec3::X) - Vec3::new(1., 0., 3.)).norm() < 1e-12);
        let child = parent
            .node(&node(
                "<matrix>1 2 0 1  0 1 0 2  0 0 -1 3  0 0 0 1</matrix>",
            ))
            .unwrap();
        assert!(!child.mirrored());
        assert!((child.point(Vec3::Y) - parent.point(Vec3::new(3., 3., 3.))).norm() < 1e-12);
    }

    #[test]
    fn malformed_assets_and_transforms_are_rejected() {
        for asset in [
            "<unit meter='0'/>",
            "<unit meter='NaN'/>",
            "<up_axis>A_UP</up_axis>",
            "<unit/><unit/>",
        ] {
            assert!(Transform::asset(&node(&format!("<asset>{asset}</asset>"))).is_err());
        }
        for data in [
            "<translate>0 0 NaN</translate>",
            "<scale>1 2</scale>",
            "<scale>1 0 1</scale>",
            "<rotate>0 0 0 45</rotate>",
            "<rotate>1 0 0 90 2</rotate>",
            "<matrix>1 0 0 0 0 1 0 0 0 0 1 0 1 0 0 1</matrix>",
            "<matrix>1 1 0 0 2 2 0 0 0 0 1 0 0 0 0 1</matrix>",
            "<scale>1e300 1 1</scale><translate>1e30 0 0</translate>",
            "<skew/>",
            "<lookat/>",
        ] {
            assert!(Transform::IDENTITY.node(&node(data)).is_err(), "{data}");
        }
    }
}
