// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Beam section bases of `src/chrono/fea`: the drawing profile of
//! `ChBeamSectionShape` and its circular, rectangular and polyline
//! variants, and the drawing part of the `ChBeamSection` base. Lengths are
//! in metres in the local Y/Z plane of the section; the physical laws live
//! in [`crate::beam`].

use crate::math::Vec3;
pub use crate::render::fea::SectionLine;

mod cosserat;
use crate::render::fea::{circular_section, polyline_section, rectangular_section};
pub use cosserat::CosseratSection;

/// Kind and inputs of a [`SectionShape`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShapeKind {
    /// `ChBeamSectionShapeCircular`: radius and number of segments.
    Circular { radius: f64, resolution: usize },
    /// `ChBeamSectionShapeRectangular`: full widths along Y and Z.
    Rectangular { width_y: f64, width_z: f64 },
    /// `ChBeamSectionShapePolyline`: open polylines with smoothed normals.
    Polyline,
}

/// `ChBeamSectionShape`: a 2D profile of lines in the Y/Z plane, each with
/// one unit normal per point, used to draw a beam. It has no physical
/// meaning.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionShape {
    kind: ShapeKind,
    lines: Vec<SectionLine>,
}

impl SectionShape {
    /// Default segment count of `ChBeamSectionShapeCircular`.
    pub const DEFAULT_RESOLUTION: usize = 10;
    /// Largest segment count of one circle.
    pub const MAX_RESOLUTION: usize = 4096;
    /// Largest number of points over all polylines.
    pub const MAX_POINTS: usize = 65536;

    /// `ChBeamSectionShapeCircular(radius, resolution)`. Rejects a negative
    /// or non-finite radius and a resolution outside 1..=MAX_RESOLUTION.
    pub fn circular(radius: f64, resolution: usize) -> Option<Self> {
        if !(radius.is_finite() && radius >= 0.)
            || !(1..=Self::MAX_RESOLUTION).contains(&resolution)
        {
            return None;
        }
        Some(Self {
            kind: ShapeKind::Circular { radius, resolution },
            lines: circular_section(radius, resolution),
        })
    }

    /// `ChBeamSectionShapeRectangular(width_y, width_z)`: four lines, one
    /// per side, counterclockwise from the side at -Z.
    pub fn rectangular(width_y: f64, width_z: f64) -> Option<Self> {
        if ![width_y, width_z]
            .into_iter()
            .all(|w| w.is_finite() && w >= 0.)
        {
            return None;
        }
        Some(Self {
            kind: ShapeKind::Rectangular { width_y, width_z },
            lines: rectangular_section(width_y, width_z),
        })
    }

    /// `ChBeamSectionShapePolyline`: points of each line in the Y/Z plane
    /// (their X is ignored). Each normal is the left perpendicular of the
    /// chord between the neighbours. Rejects a line of fewer than two
    /// points, a zero chord, non-finite values and more than MAX_POINTS
    /// points in all.
    pub fn polyline(lines: &[Vec<Vec3>]) -> Option<Self> {
        let total = lines
            .iter()
            .try_fold(0usize, |n, l| n.checked_add(l.len()))?;
        if total > Self::MAX_POINTS
            || !lines
                .iter()
                .flatten()
                .all(|p| p.y.is_finite() && p.z.is_finite())
        {
            return None;
        }
        let planar: Vec<Vec<Vec3>> = lines
            .iter()
            .map(|l| l.iter().map(|p| Vec3::new(0., p.y, p.z)).collect())
            .collect();
        Some(Self {
            kind: ShapeKind::Polyline,
            lines: polyline_section(&planar)?,
        })
    }

    pub fn kind(&self) -> ShapeKind {
        self.kind
    }
    /// All lines with their points and normals.
    pub fn lines(&self) -> &[SectionLine] {
        &self.lines
    }
    /// `GetNumLines`.
    pub fn num_lines(&self) -> usize {
        self.lines.len()
    }
    /// `GetNumPoints(i_line)`; `None` for an absent line.
    pub fn num_points(&self, line: usize) -> Option<usize> {
        Some(self.lines.get(line)?.points.len())
    }
    /// `GetPoints(i_line)`; `None` for an absent line.
    pub fn points(&self, line: usize) -> Option<&[Vec3]> {
        Some(&self.lines.get(line)?.points)
    }
    /// `GetNormals(i_line)`; `None` for an absent line.
    pub fn normals(&self, line: usize) -> Option<&[Vec3]> {
        Some(&self.lines.get(line)?.normals)
    }

    /// `GetAABB`: `[ymin, ymax, zmin, zmax]`. Circles and rectangles use
    /// their closed forms; a polyline takes the extremes of its points,
    /// which is the documented behaviour of the C++ base class (its point
    /// loop increments the line index and reads past the last line, so
    /// the compiled call has no defined result). An empty polyline gives the C++
    /// start values `[1e30, -1e30, 1e30, -1e30]`.
    pub fn aabb(&self) -> [f64; 4] {
        match self.kind {
            ShapeKind::Circular { radius, .. } => [-radius, radius, -radius, radius],
            ShapeKind::Rectangular { width_y, width_z } => {
                [-width_y * 0.5, width_y * 0.5, -width_z * 0.5, width_z * 0.5]
            }
            ShapeKind::Polyline => self
                .lines
                .iter()
                .flat_map(|l| &l.points)
                .fold([1e30, -1e30, 1e30, -1e30], |[a, b, c, d], p| {
                    [a.min(p.y), b.max(p.y), c.min(p.z), d.max(p.z)]
                }),
        }
    }
}

/// Drawing part of the `ChBeamSection` base class, shared by the Euler,
/// Cosserat and Timoshenko sections. The default profile is a 1 cm square.
#[derive(Clone, Debug, PartialEq)]
pub struct BeamSection {
    draw_shape: SectionShape,
}

impl Default for BeamSection {
    fn default() -> Self {
        Self {
            draw_shape: SectionShape {
                kind: ShapeKind::Rectangular {
                    width_y: 0.01,
                    width_z: 0.01,
                },
                lines: rectangular_section(0.01, 0.01),
            },
        }
    }
}

impl BeamSection {
    /// `SetDrawShape`.
    pub fn set_draw_shape(&mut self, shape: SectionShape) {
        self.draw_shape = shape;
    }
    /// `GetDrawShape`.
    pub fn draw_shape(&self) -> &SectionShape {
        &self.draw_shape
    }
    /// `SetDrawThickness`: a centered rectangle. Invalid widths leave the
    /// profile unchanged and return `None`.
    pub fn set_draw_thickness(&mut self, width_y: f64, width_z: f64) -> Option<()> {
        self.draw_shape = SectionShape::rectangular(width_y, width_z)?;
        Some(())
    }
    /// `SetCircular`: obsolete in C++, kept there for backward
    /// compatibility with an empty body. The flag has no effect: the
    /// profile stays as it is.
    pub fn set_circular(&mut self, _circular: bool) {}
    /// `SetDrawCircularRadius`: a centered circle of ten segments. An
    /// invalid radius leaves the profile unchanged and returns `None`.
    pub fn set_draw_circular_radius(&mut self, radius: f64) -> Option<()> {
        self.draw_shape = SectionShape::circular(radius, SectionShape::DEFAULT_RESOLUTION)?;
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejected_inputs_keep_the_profile() {
        let mut base = BeamSection::default();
        let start = base.clone();
        assert!(base.set_draw_thickness(-1., 0.1).is_none());
        assert!(base.set_draw_circular_radius(f64::NAN).is_none());
        assert_eq!(base, start);
        assert!(SectionShape::circular(0.1, 0).is_none());
        assert!(SectionShape::circular(0.1, SectionShape::MAX_RESOLUTION + 1).is_none());
        assert!(SectionShape::polyline(&[vec![Vec3::ZERO]]).is_none());
        assert!(SectionShape::polyline(&[vec![Vec3::ZERO, Vec3::ZERO]]).is_none());
    }
}
