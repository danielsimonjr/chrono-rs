// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The default queries of the `ChTerrain` base class
//! (`src/chrono_vehicle/ChTerrain.cpp`): a horizontal plane through the
//! world origin with friction 0.8. The registered height, point, normal and
//! friction functors of C++ are read only by derived terrains; the base
//! queries ignore them.

use super::WorldFrame;
use crate::{math::Vec3, terrain::Sample};

/// `ChTerrain::GetCoefficientFriction`: the `float` 0.8 widened to double.
pub const DEFAULT_FRICTION: f64 = 0.8_f32 as f64;

/// The base `ChTerrain` in a given world frame.
///
/// `GetPoint` of C++ returns `(x, y, 0)` for every world frame, which in a
/// Y-up world is not below the location and contradicts the vertical normal
/// of `GetNormal`. By default [Self::point] projects the location onto the
/// horizontal plane of the world frame, the documented "point on the terrain
/// below the location". [Self::compiled_quirks] restores `(x, y, 0)`. Both
/// agree in an ISO world.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BaseTerrain {
    pub world: WorldFrame,
    /// Return the compiled `(x, y, 0)` from [Self::point] in any world frame.
    pub compiled_quirks: bool,
}

impl BaseTerrain {
    /// `ChTerrain::GetHeight`: 0 m everywhere.
    pub fn height(&self, _loc: Vec3) -> f64 {
        0.
    }

    /// `ChTerrain::GetPoint`. `None` for a non-finite location.
    pub fn point(&self, loc: Vec3) -> Option<Vec3> {
        if !loc.is_finite() {
            return None;
        }
        Some(if self.compiled_quirks {
            Vec3::new(loc.x, loc.y, 0.)
        } else {
            self.world.project(loc)
        })
    }

    /// `ChTerrain::GetNormal`: the world vertical.
    pub fn normal(&self, _loc: Vec3) -> Vec3 {
        self.world.vertical()
    }

    /// `ChTerrain::GetCoefficientFriction`.
    pub fn friction(&self, _loc: Vec3) -> f64 {
        DEFAULT_FRICTION
    }

    /// `ChTerrain::GetProperties`: point, height, normal and friction.
    pub fn properties(&self, loc: Vec3) -> Option<Sample> {
        Some(Sample {
            point: self.point(loc)?,
            height: self.height(loc),
            normal: self.normal(loc),
            friction: self.friction(loc),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn y_up_point_drops_the_vertical_component_unless_quirk() {
        let loc = Vec3::new(1., 2., 3.);
        let mut t = BaseTerrain {
            world: WorldFrame::y_up(),
            compiled_quirks: false,
        };
        assert_eq!(t.point(loc), Some(Vec3::new(1., 0., 3.)));
        assert_eq!(t.normal(loc), Vec3::Y);
        t.compiled_quirks = true;
        assert_eq!(t.point(loc), Some(Vec3::new(1., 2., 0.)));
        assert_eq!(
            BaseTerrain::default().point(loc),
            Some(Vec3::new(1., 2., 0.))
        );
        assert_eq!(DEFAULT_FRICTION, f64::from(0.8f32));
        assert!(t.properties(Vec3::new(f64::NAN, 0., 0.)).is_none());
    }
}
