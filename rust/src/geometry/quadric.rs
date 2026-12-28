// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Cone and ellipsoid geometry from ChCone.cpp and ChEllipsoid.cpp.
//! Analytic centroidal moments and upstream getter values use separate fields.
//! Optional parallel-ring tessellation builds a closed connected surface.
use super::{any::AnyGeometry, archive::MAX_BYTES, Aabb, Cuboid, Cylinder};
use crate::{math::Vec3, surface::TriangleMesh};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QuadricProperties {
    pub volume: f64,
    pub bounds: Aabb,
    pub bounding_radius: f64,
    /// Center of mass of the uniform solid in local coordinates.
    pub center: Vec3,
    /// Principal moments per unit mass about the physical center of mass.
    pub gyration: Vec3,
    /// Historical local origin returned by ChCone before #604. Use `center` for the corrected centroid.
    pub chrono_barycenter: Vec3,
    /// Historical getter values used by archived replays. ChCone uses the
    /// axis midpoint. Before #602 the ellipsoid getter returned one quarter
    /// of the physical moment. Use `gyration` for the corrected ellipsoid.
    pub chrono_gyration: Vec3,
}

impl QuadricProperties {
    fn valid(&self) -> bool {
        self.volume.is_finite()
            && self.volume > 0.
            && self.bounding_radius.is_finite()
            && [self.gyration, self.chrono_gyration]
                .iter()
                .all(|m| m.is_finite() && m.x > 0. && m.y > 0. && m.z > 0.)
    }
}

/// Local origin halfway up the axis. Base at negative Z, apex at positive Z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cone(Cylinder);

impl Cone {
    /// A cone that may have a zero radius or height, as a collision shape
    /// stores it.
    pub(crate) fn sized(radius: f64, height: f64) -> Option<Self> {
        Self::new(radius, height).or_else(|| Some(Self(Cylinder::sized(radius, height)?)))
    }

    pub fn new(radius: f64, height: f64) -> Option<Self> {
        let cone = Self(Cylinder::new(radius, height)?);
        cone.properties().valid().then_some(cone)
    }

    pub fn radius(self) -> f64 {
        self.0.radius()
    }
    pub fn height(self) -> f64 {
        self.0.height()
    }

    pub fn properties(self) -> QuadricProperties {
        let (r, h) = (self.radius(), self.height());
        let half = Vec3::new(r, r, h * 0.5);
        let axial = 0.3 * r * r;
        let centroidal = 0.15 * r * r + (3. / 80.) * h * h;
        let midpoint = 0.15 * r * r + 0.1 * h * h;
        QuadricProperties {
            volume: (PI / 3.) * r * r * h,
            center: Vec3::new(0., 0., -0.25 * h),
            gyration: Vec3::new(centroidal, centroidal, axial),
            bounds: Aabb {
                min: -half,
                max: half,
            },
            bounding_radius: crate::math::hypot(r, h * 0.5),
            chrono_barycenter: Vec3::ZERO,
            chrono_gyration: Vec3::new(midpoint, midpoint, axial),
        }
    }

    /// Closed polygonal base and side, with one shared apex and base center.
    pub fn mesh(self, segments: usize) -> Option<TriangleMesh> {
        let r = self.radius();
        let half = self.height() * 0.5;
        rings(segments, 2, half, |_, phi| {
            Vec3::new(r * phi.cos(), r * phi.sin(), -half)
        })
    }

    /// The ChArchiveJSON document `{"solid": {...}}` of ChCone.
    pub fn to_archive(self) -> String {
        AnyGeometry::Cone(Some(self))
            .to_named_archive("solid", MAX_BYTES)
            .unwrap_or_default()
    }

    /// Read the class archive. None for dimensions that `new` refuses, such
    /// as a zero size, which `AnyGeometry::from_archive` keeps as C++ does.
    pub fn from_archive(text: &str) -> Option<Self> {
        match AnyGeometry::of_class(text, MAX_BYTES, "solid", "ChCone")? {
            AnyGeometry::Cone(solid) => {
                solid.filter(|s| Self::new(s.radius(), s.height()).is_some())
            }
            _ => None,
        }
    }
}

/// Ellipsoid specified by the three full axes as in ChEllipsoid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipsoid(Cuboid);

impl Ellipsoid {
    /// An ellipsoid that may have zero axes, as a collision shape stores it.
    pub(crate) fn sized(axes: Vec3) -> Option<Self> {
        Self::new(axes).or_else(|| Some(Self(Cuboid::sized(axes)?)))
    }

    pub fn new(axes: Vec3) -> Option<Self> {
        let shape = Self(Cuboid::new(axes)?);
        shape.properties().valid().then_some(shape)
    }

    pub fn axes(self) -> Vec3 {
        self.0.lengths()
    }
    pub fn semiaxes(self) -> Vec3 {
        self.0.bounds().max
    }

    pub fn properties(self) -> QuadricProperties {
        let Vec3 { x, y, z } = self.semiaxes();
        let [xx, yy, zz] = [x, y, z].map(|q| 0.2 * q * q);
        let gyration = Vec3::new(yy + zz, zz + xx, xx + yy);
        QuadricProperties {
            volume: (4. * PI / 3.) * x * y * z,
            center: Vec3::ZERO,
            gyration,
            bounds: self.0.bounds(),
            bounding_radius: x.max(y).max(z),
            chrono_barycenter: Vec3::ZERO,
            chrono_gyration: gyration * 0.25,
        }
    }

    /// Closed latitude mesh with shared poles and no duplicated seam.
    pub fn mesh(self, segments: usize, bands: usize) -> Option<TriangleMesh> {
        let r = self.semiaxes();
        rings(segments, bands, r.z, |theta, phi| {
            Vec3::new(
                r.x * phi.cos() * theta.cos(),
                r.y * phi.sin() * theta.cos(),
                r.z * theta.sin(),
            )
        })
    }

    /// The ChArchiveJSON document `{"solid": {...}}` of ChEllipsoid.
    pub fn to_archive(self) -> String {
        AnyGeometry::Ellipsoid(Some(self))
            .to_named_archive("solid", MAX_BYTES)
            .unwrap_or_default()
    }

    /// Read the class archive. None for dimensions that `new` refuses, such
    /// as a zero size, which `AnyGeometry::from_archive` keeps as C++ does.
    pub fn from_archive(text: &str) -> Option<Self> {
        match AnyGeometry::of_class(text, MAX_BYTES, "solid", "ChEllipsoid")? {
            AnyGeometry::Ellipsoid(solid) => solid.filter(|s| Self::new(s.axes()).is_some()),
            _ => None,
        }
    }
}

// Every latitude strip except the polar caps contributes two triangles
// per segment. Bound the product before computing allocation sizes.
fn rings(
    segments: usize,
    bands: usize,
    half: f64,
    point: impl Fn(f64, f64) -> Vec3,
) -> Option<TriangleMesh> {
    if segments < 3 || bands < 2 {
        return None;
    }
    let n = segments.checked_mul(bands - 1)?;
    if n > 1 << 15 {
        return None;
    }
    let mut vertices = Vec::with_capacity(n + 2);
    let mut faces = Vec::with_capacity(n * 2);
    vertices.push(Vec3::new(0., 0., -half));
    for k in 1..bands {
        let theta = PI * (k as f64 / bands as f64 - 0.5);
        for j in 0..segments {
            vertices.push(point(theta, TAU * j as f64 / segments as f64));
        }
    }
    let top = vertices.len();
    vertices.push(Vec3::new(0., 0., half));
    for j in 0..segments {
        let mut a = 1 + j;
        let mut b = 1 + (j + 1) % segments;
        faces.push([0, b, a]);
        for _ in 2..bands {
            faces.extend([[a, b, a + segments], [b, b + segments, a + segments]]);
            a += segments;
            b += segments;
        }
        faces.push([a, b, top]);
    }
    TriangleMesh::new(vertices, faces).ok()
}
