// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Rounded solid geometry from ChRoundedBox.cpp and ChRoundedCylinder.cpp.
//! All dimensions are outer dimensions, with the local center at the origin.
//! Integrate at unit scale to avoid overflow in the fifth-order moments.

use super::{splat, Aabb, Cuboid, Cylinder};
use crate::{math::Vec3, vehicle_json::Object};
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

    /// Standalone GCC version-zero ChArchiveJSON value named `solid`.
    pub fn to_archive(self) -> String {
        let Vec3 { x, y, z } = self.lengths();
        let s = self.sphere_radius;
        format!(
            r#"{{"solid":{{"{BOX}":0,"{VOLUME}":0,"{GEOMETRY}":0,"{KIND}":"ROUNDED_BOX","lengths":{{"{VECTOR}":0,"x":{x},"y":{y},"z":{z}}},"srad":{s}}}}}"#
        )
    }

    pub fn from_archive(text: &str) -> Option<Self> {
        let root = archive(text)?;
        let o = root.object("solid")?;
        let l = o.object("lengths")?;
        if !o.only_keys(&[BOX, VOLUME, GEOMETRY, KIND, "lengths", "srad"])
            || o.id(BOX)? != 0
            || o.id(VOLUME)? != 0
            || o.string(KIND)? != "ROUNDED_BOX"
            || !l.only_keys(&[VECTOR, "x", "y", "z"])
            || l.id(VECTOR)? != 0
        {
            return None;
        }
        Self::new(
            Vec3::new(l.number("x")?, l.number("y")?, l.number("z")?),
            o.number("srad")?,
        )
    }
}

impl RoundedCylinder {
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
        let bound = (radius - sweep).hypot(half - sweep) + sweep;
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

    /// ChRoundedCylinder serializes ChGeometry directly, omitting ChVolume.
    pub fn to_archive(self) -> String {
        let (r, h, sr) = (self.radius(), self.height(), self.sphere_radius);
        format!(
            r#"{{"solid":{{"{CYLINDER}":0,"{GEOMETRY}":0,"{KIND}":"ROUNDED_CYLINDER","r":{r},"h":{h},"sr":{sr}}}}}"#
        )
    }

    pub fn from_archive(text: &str) -> Option<Self> {
        let root = archive(text)?;
        let o = root.object("solid")?;
        if !o.only_keys(&[CYLINDER, GEOMETRY, KIND, "r", "h", "sr"])
            || o.id(CYLINDER)? != 0
            || o.string(KIND)? != "ROUNDED_CYLINDER"
        {
            return None;
        }
        Self::new(o.number("r")?, o.number("h")?, o.number("sr")?)
    }
}

const BOX: &str = "_version_ChRoundedBox";
const CYLINDER: &str = "_version_ChRoundedCylinder";
const VOLUME: &str = "_version_N6chrono8ChVolumeE";
const GEOMETRY: &str = "_version_N6chrono10ChGeometryE";
const KIND: &str = "ChGeometry__Type";
const VECTOR: &str = "_version_N6chrono9ChVector3IdEE";

fn archive(text: &str) -> Option<Object> {
    if text.len() > 4096 {
        return None;
    }
    let root = Object::parse_archive(text)?;
    (root.only_keys(&["solid"]) && root.object("solid")?.id(GEOMETRY)? == 0).then_some(root)
}
