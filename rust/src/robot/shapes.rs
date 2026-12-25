//! Visual and collision shapes of the robot models in `src/chrono_models/robot`.
//!
//! The C++ parts call `AddVisualizationAssets` and `AddCollisionShapes` on
//! their bodies. A [`PartShape`] holds one such shape as data: the body index,
//! the form with its dimensions, the frame in the body reference frame and the
//! color. A mesh form names its file relative to the Chrono data directory;
//! the caller loads the file. Units are meters.

use crate::{
    color::Color,
    math::{Frame, Quat, Vec3},
};
use std::fmt::Write;

/// Form and dimensions of a robot shape in its own frame.
#[derive(Clone, Debug, PartialEq)]
pub enum ShapeForm {
    /// Box with the given side lengths.
    Cuboid(Vec3),
    /// Sphere of the given radius.
    Sphere(f64),
    /// Cylinder about the z axis, centered at the frame.
    Cylinder {
        /// Radius.
        radius: f64,
        /// Length along z.
        height: f64,
    },
    /// Open polyline through the points, as a `ChLinePath` of segments.
    Polyline(Vec<Vec3>),
    /// Triangle mesh of an OBJ or STL file.
    Mesh {
        /// File relative to the Chrono data directory.
        file: String,
        /// Radius of the swept sphere, zero for a visual shape.
        sweep_radius: f64,
    },
    /// Convex hull of the vertices of a mesh file.
    Hull {
        /// File relative to the Chrono data directory.
        file: String,
    },
}

impl ShapeForm {
    /// Name of the form in the JSON text.
    pub fn name(&self) -> &'static str {
        match self {
            ShapeForm::Cuboid(_) => "box",
            ShapeForm::Sphere(_) => "sphere",
            ShapeForm::Cylinder { .. } => "cylinder",
            ShapeForm::Polyline(_) => "polyline",
            ShapeForm::Mesh { .. } => "mesh",
            ShapeForm::Hull { .. } => "hull",
        }
    }

    /// True when every dimension is finite and none is negative.
    pub fn is_valid(&self) -> bool {
        let size = |v: f64| v.is_finite() && v >= 0.;
        match self {
            ShapeForm::Cuboid(d) => size(d.x) && size(d.y) && size(d.z),
            ShapeForm::Sphere(r) => size(*r),
            ShapeForm::Cylinder { radius, height } => size(*radius) && size(*height),
            ShapeForm::Polyline(points) => points.iter().all(|p| p.is_finite()),
            ShapeForm::Mesh { sweep_radius, .. } => size(*sweep_radius),
            ShapeForm::Hull { .. } => true,
        }
    }
}

/// One shape on a robot body.
#[derive(Clone, Debug, PartialEq)]
pub struct PartShape {
    /// Index of the body that carries the shape.
    pub body: usize,
    /// Form and dimensions.
    pub form: ShapeForm,
    /// Frame of the shape in the body reference frame.
    pub frame: Frame,
    /// Color, or `None` when the C++ gives the shape no material.
    pub color: Option<Color>,
}

impl PartShape {
    /// Shape at `frame` without a color.
    pub fn new(body: usize, form: ShapeForm, frame: Frame) -> PartShape {
        PartShape {
            body,
            form,
            frame,
            color: None,
        }
    }

    /// The shape with `color`.
    #[must_use]
    pub fn colored(mut self, color: Color) -> PartShape {
        self.color = Some(color);
        self
    }
}

/// `text` as a JSON string.
pub fn json_text(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for c in text.chars() {
        match c {
            '"' | '\\' => {
                out.push('\\');
                out.push(c);
            }
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// `values` as a JSON array. The shortest decimal of each number reads back
/// to the same bits; a number that is not finite becomes `null`.
pub fn json_numbers(values: &[f64]) -> String {
    let items: Vec<String> = values
        .iter()
        .map(|v| {
            if v.is_finite() {
                format!("{v:?}")
            } else {
                "null".to_string()
            }
        })
        .collect();
    format!("[{}]", items.join(","))
}

fn vector(v: Vec3) -> String {
    json_numbers(&[v.x, v.y, v.z])
}

/// `shapes` as a JSON array of objects with `body`, `kind`, the dimensions of
/// the kind, `position`, `rotation` (w, x, y, z) and `color` (RGB or null).
pub fn json_shapes(shapes: &[PartShape]) -> String {
    let items: Vec<String> = shapes
        .iter()
        .map(|s| {
            let form = match &s.form {
                ShapeForm::Cuboid(d) => format!("\"lengths\":{}", vector(*d)),
                ShapeForm::Sphere(r) => format!("\"radius\":{r:?}"),
                ShapeForm::Cylinder { radius, height } => {
                    format!("\"radius\":{radius:?},\"height\":{height:?}")
                }
                ShapeForm::Polyline(points) => {
                    let points: Vec<String> = points.iter().map(|p| vector(*p)).collect();
                    format!("\"points\":[{}]", points.join(","))
                }
                ShapeForm::Mesh { file, sweep_radius } => {
                    format!(
                        "\"file\":{},\"sweepRadius\":{sweep_radius:?}",
                        json_text(file)
                    )
                }
                ShapeForm::Hull { file } => format!("\"file\":{}", json_text(file)),
            };
            let Quat { w, x, y, z } = s.frame.rotation;
            let color = s.color.map_or("null".to_string(), |c| {
                json_numbers(&[c.r, c.g, c.b].map(f64::from))
            });
            format!(
                "{{\"body\":{},\"kind\":\"{}\",{form},\"position\":{},\"rotation\":{},\"color\":{color}}}",
                s.body,
                s.form.name(),
                vector(s.frame.position),
                json_numbers(&[w, x, y, z]),
            )
        })
        .collect();
    format!("[{}]", items.join(","))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn json_escapes_text_and_keeps_every_bit() {
        assert_eq!(json_text("a\"b\\c\n"), "\"a\\\"b\\\\c\\u000a\"");
        assert_eq!(
            json_numbers(&[0.1, -0., 1e300, f64::NAN]),
            "[0.1,-0.0,1e300,null]"
        );
        let line = ShapeForm::Polyline(vec![Vec3::ZERO, Vec3::X]);
        let text = json_shapes(&[PartShape::new(3, line, Frame::IDENTITY)]);
        assert_eq!(
            text,
            "[{\"body\":3,\"kind\":\"polyline\",\"points\":[[0.0,0.0,0.0],[1.0,0.0,0.0]],\
             \"position\":[0.0,0.0,0.0],\"rotation\":[1.0,0.0,0.0,0.0],\"color\":null}]"
        );
    }

    #[test]
    fn forms_reject_negative_and_non_finite_dimensions() {
        assert!(ShapeForm::Sphere(0.1).is_valid());
        assert!(!ShapeForm::Sphere(-0.1).is_valid());
        assert!(!ShapeForm::Cuboid(Vec3::new(1., f64::NAN, 1.)).is_valid());
        assert!(!ShapeForm::Cylinder {
            radius: 1.,
            height: -1.
        }
        .is_valid());
        assert!(!ShapeForm::Polyline(vec![Vec3::new(f64::INFINITY, 0., 0.)]).is_valid());
    }
}
