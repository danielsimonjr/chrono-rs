// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Rounded solid geometry from ChRoundedBox.cpp and ChRoundedCylinder.cpp.
//! All dimensions are outer dimensions, with the local center at the origin.
//! Integrate at unit scale to avoid overflow in the fifth-order moments.

use super::{any::AnyGeometry, archive::MAX_BYTES, splat, Aabb, Cuboid, Cylinder};
use crate::math::Vec3;
use std::f64::consts::{PI, TAU};

/// Unit-mass principal moments, local bounds and enclosing sphere radius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoundedProperties {
    pub center: Vec3,
    pub volume: f64,
    pub gyration: Vec3,
    pub bounds: Aabb,
    pub bounding_radius: f64,
    /// The requested sweep clamped to the smallest outer half-dimension.
    pub effective_radius: f64,
}

impl RoundedProperties {
    /// A rounded solid without volume: only its bounds and bounding radius.
    fn flat(half: Vec3, bound: f64, sweep: f64) -> Self {
        Self {
            center: Vec3::ZERO,
            volume: 0.,
            gyration: Vec3::ZERO,
            bounds: Aabb {
                min: -half,
                max: half,
            },
            bounding_radius: bound,
            effective_radius: sweep,
        }
    }

    fn scaled(
        scale: f64,
        volume: f64,
        moments: Vec3,
        half: Vec3,
        bound: f64,
        sweep: f64,
    ) -> Option<Self> {
        if ![volume, moments.x, moments.y, moments.z]
            .iter()
            .all(|x| x.is_normal() && *x > 0.)
        {
            return None;
        }
        let gyration = moments / volume * scale * scale;
        let volume = volume * scale * scale * scale;
        if ![volume, gyration.x, gyration.y, gyration.z, bound]
            .iter()
            .all(|x| x.is_finite() && *x > 0.)
        {
            return None;
        }
        Some(Self {
            center: Vec3::ZERO,
            volume,
            gyration,
            bounds: Aabb {
                min: -half,
                max: half,
            },
            bounding_radius: bound,
            effective_radius: sweep,
        })
    }
}

/// Rounded box with a retained (unclamped) authored sweep radius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoundedBox {
    outer: Cuboid,
    sphere_radius: f64,
    properties: RoundedProperties,
}

/// Z-aligned rounded cylinder. Height includes the two rounded ends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoundedCylinder {
    outer: Cylinder,
    sphere_radius: f64,
    properties: RoundedProperties,
}

// Integral of x² over the inner box, six face slabs, twelve quarter
// cylinders and eight spherical octants. x,y,z are inner half-lengths.
fn second(x: f64, y: f64, z: f64, s: f64) -> f64 {
    let m00 = PI / 4. * s * s;
    let m10 = s * s * s / 3.;
    let m20 = PI * s.powi(4) / 16.;
    let core = 8. * x * y * z * x * x / 3.;
    let slabs =
        8. * s * y * z * ((x + s / 2.).powi(2) + s * s / 12.) + 8. * s * x * (y + z) * x * x / 3.;
    let edges = 8. * x * m00 * x * x / 3. + 8. * (y + z) * (x * x * m00 + 2. * x * m10 + m20);
    let corners = 8. * PI * s.powi(3) * (x * x / 6. + x * s / 8. + s * s / 30.);
    core + slabs + edges + corners
}

impl RoundedBox {
    /// A rounded box that may have zero lengths, as a collision shape stores
    /// it. Without volume it has no mass properties, only bounds.
    pub(crate) fn sized(lengths: Vec3, sphere_radius: f64) -> Option<Self> {
        if let Some(solid) = Self::new(lengths, sphere_radius) {
            return Some(solid);
        }
        let outer = Cuboid::sized(lengths)?;
        if !sphere_radius.is_finite() || sphere_radius < 0. {
            return None;
        }
        let half = lengths * 0.5;
        let sweep = sphere_radius.min(half.x).min(half.y).min(half.z);
        let bound = (half - splat(sweep)).norm() + sweep;
        Some(Self {
            outer,
            sphere_radius,
            properties: RoundedProperties::flat(half, bound, sweep),
        })
    }

    pub fn new(lengths: Vec3, sphere_radius: f64) -> Option<Self> {
        let outer = Cuboid::new(lengths)?;
        if !sphere_radius.is_finite() || sphere_radius < 0. {
            return None;
        }
        let half = outer.bounds().max;
        let sweep = sphere_radius.min(half.x).min(half.y).min(half.z);
        let scale = half.x.max(half.y).max(half.z);
        let core = half - splat(sweep);
        let Vec3 { x, y, z } = core / scale;
        let s = sweep / scale;
        let volume = 8. * x * y * z
            + 8. * s * (x * y + y * z + z * x)
            + 2. * PI * s * s * (x + y + z)
            + 4. * PI / 3. * s * s * s;
        let xx = second(x, y, z, s);
        let yy = second(y, z, x, s);
        let zz = second(z, x, y, s);
        let moments = Vec3::new(yy + zz, zz + xx, xx + yy);
        let properties =
            RoundedProperties::scaled(scale, volume, moments, half, core.norm() + sweep, sweep)?;
        Some(Self {
            outer,
            sphere_radius,
            properties,
        })
    }
    pub fn lengths(self) -> Vec3 {
        self.outer.lengths()
    }
    pub fn sphere_radius(self) -> f64 {
        self.sphere_radius
    }
    pub fn properties(self) -> RoundedProperties {
        self.properties
    }

    /// Chrono's parameters sample the enclosing box, including its corners.
    /// This is not a point containment or projection query.
    pub fn evaluate(self, uvw: Vec3) -> Option<Vec3> {
        let l = self.lengths();
        let p = Vec3::new(
            l.x * (uvw.x - 0.5),
            l.y * (uvw.y - 0.5),
            l.z * (uvw.z - 0.5),
        );
        p.is_finite().then_some(p)
    }

    /// The ChArchiveJSON document `{"solid": {...}}` of ChRoundedBox.
    pub fn to_archive(self) -> String {
        AnyGeometry::RoundedBox(Some(self))
            .to_named_archive("solid", MAX_BYTES)
            .unwrap_or_default()
    }

    /// Read the class archive. None for dimensions that `new` refuses, such
    /// as a zero size, which `AnyGeometry::from_archive` keeps as C++ does.
    pub fn from_archive(text: &str) -> Option<Self> {
        match AnyGeometry::of_class(text, MAX_BYTES, "solid", "ChRoundedBox")? {
            AnyGeometry::RoundedBox(solid) => {
                solid.filter(|s| Self::new(s.lengths(), s.sphere_radius()).is_some())
            }
            _ => None,
        }
    }
}

impl RoundedCylinder {
    /// A rounded cylinder that may have a zero radius or height, as a
    /// collision shape stores it. Without volume it has no mass properties,
    /// only bounds.
    pub(crate) fn sized(radius: f64, height: f64, sphere_radius: f64) -> Option<Self> {
        if let Some(solid) = Self::new(radius, height, sphere_radius) {
            return Some(solid);
        }
        let outer = Cylinder::sized(radius, height)?;
        if !sphere_radius.is_finite() || sphere_radius < 0. {
            return None;
        }
        let half = height / 2.;
        let sweep = sphere_radius.min(radius).min(half);
        let bound = crate::math::hypot(radius - sweep, half - sweep) + sweep;
        Some(Self {
            outer,
            sphere_radius,
            properties: RoundedProperties::flat(Vec3::new(radius, radius, half), bound, sweep),
        })
    }

    pub fn new(radius: f64, height: f64, sphere_radius: f64) -> Option<Self> {
        let outer = Cylinder::new(radius, height)?;
        if !sphere_radius.is_finite() || sphere_radius < 0. {
            return None;
        }
        let half = height / 2.;
        let sweep = sphere_radius.min(radius).min(half);
        let scale = radius.max(half);
        let (a, c, s, r) = (
            (radius - sweep) / scale,
            (half - sweep) / scale,
            sweep / scale,
            radius / scale,
        );
        // Central cylinder and one flat end disk, including the parallel-axis term.
        let v1 = PI * r * r * 2. * c;
        let z1 = v1 * r * r / 2.;
        let x1 = v1 * (r * r / 4. + c * c / 3.);
        let v2 = PI * a * a * s;
        let z2 = v2 * a * a / 2.;
        let x2 = v2 * (a * a / 4. + s * s / 12. + (c + s / 2.).powi(2));
        // One rim is a quarter disk revolved about the Z axis.
        let m00 = PI / 4. * s * s;
        let m10 = s.powi(3) / 3.;
        let m20 = PI * s.powi(4) / 16.;
        let m11 = s.powi(4) / 8.;
        let m12 = s.powi(5) / 15.;
        let v3 = TAU * (a * m00 + m10);
        let z3 = TAU * (a * a * a * m00 + 3. * a * a * m10 + 3. * a * m20 + 2. * m12);
        let x3 = z3 / 2.
            + TAU * (a * (c * c * m00 + 2. * c * m10 + m20) + c * c * m10 + 2. * c * m11 + m12);
        let volume = v1 + 2. * (v2 + v3);
        let x = x1 + 2. * (x2 + x3);
        let moments = Vec3::new(x, x, z1 + 2. * (z2 + z3));
        let bound = crate::math::hypot(radius - sweep, half - sweep) + sweep;
        let properties = RoundedProperties::scaled(
            scale,
            volume,
            moments,
            Vec3::new(radius, radius, half),
            bound,
            sweep,
        )?;
        Some(Self {
            outer,
            sphere_radius,
            properties,
        })
    }
    pub fn radius(self) -> f64 {
        self.outer.radius()
    }
    pub fn height(self) -> f64 {
        self.outer.height()
    }
    pub fn sphere_radius(self) -> f64 {
        self.sphere_radius
    }
    pub fn properties(self) -> RoundedProperties {
        self.properties
    }

    /// The ChArchiveJSON document `{"solid": {...}}` of ChRoundedCylinder.
    pub fn to_archive(self) -> String {
        AnyGeometry::RoundedCylinder(Some(self))
            .to_named_archive("solid", MAX_BYTES)
            .unwrap_or_default()
    }

    /// Read the class archive. None for dimensions that `new` refuses, such
    /// as a zero size, which `AnyGeometry::from_archive` keeps as C++ does.
    pub fn from_archive(text: &str) -> Option<Self> {
        match AnyGeometry::of_class(text, MAX_BYTES, "solid", "ChRoundedCylinder")? {
            AnyGeometry::RoundedCylinder(solid) => {
                solid.filter(|s| Self::new(s.radius(), s.height(), s.sphere_radius()).is_some())
            }
            _ => None,
        }
    }
}
