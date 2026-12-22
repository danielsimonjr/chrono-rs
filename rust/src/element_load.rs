//! Distributed loaders of the FEA elements: `chrono::fea::ChLoaderGravity`
//! and `chrono::fea::ChLoaderPressure`, integrated as
//! `ChLoaderUVWdistributed::ComputeQ` and `ChLoaderUVdistributed::ComputeQ`
//! do for a `ChElementTetraCorot_4` and for one of its `ChTetrahedronFace`
//! faces. Both use the tetrahedron and triangle tables of `ChQuadrature`
//! (orders 1 to 5, [`crate::quadrature`]). The hexahedron counterparts are
//! `hexa::Element::gravity_forces` and `hexa::Element::face_pressure`.
//!
//! Units: accelerations in m/s², densities in kg/m³, volumes in m³,
//! positions in m, pressures in Pa and generalized loads in N.

use crate::math::Vec3;
use crate::quadrature::{tetrahedron_rule, triangle_rule};

/// Rejected loader input. The loader is left unchanged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A non-finite value, a non-positive volume or a face outside 0..4.
    InvalidInput,
    /// An integration order outside the `ChQuadrature` tables (1 to 5).
    /// Chrono only asserts this, which a release build skips.
    InvalidRule,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidInput => "invalid loader input",
            Self::InvalidRule => "integration order outside 1 to 5",
        })
    }
}

impl std::error::Error for Error {}

/// Corner nodes of the four faces of `ChTetrahedronFace::GetNode`, in
/// counterclockwise order seen from outside the element.
pub const TETRA_FACE_NODES: [[usize; 3]; 4] = [[2, 1, 3], [3, 0, 2], [3, 1, 0], [0, 1, 2]];

/// `ChLoaderGravity`: a body force `density * acceleration` on the volume of
/// an element.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gravity {
    /// `SetGravitationalAcceleration`, m/s². Chrono's default is
    /// (0, -9.8, 0), not the 9.81 of `ChSystem`.
    pub acceleration: Vec3,
    /// `SetNumIntPoints`: the order of the tetrahedron rule, 1 to 5.
    pub points: usize,
    /// The constructor's `mdensity`, kg/m³. The header documents that a
    /// positive value overrides the density of the element and that the
    /// default -1 keeps it.
    pub density: f64,
    /// Reproduce the compiled test `override < 0` (ChLoaderGravity.cpp:31),
    /// by which a density of exactly zero overrides the element density and
    /// gives no load. Without it, zero keeps the element density as the
    /// header (ChLoaderGravity.h:33) states.
    pub compiled_quirks: bool,
}

impl Default for Gravity {
    /// The defaults of the `ChLoaderGravity` constructor.
    fn default() -> Self {
        Self {
            acceleration: Vec3::new(0., -9.8, 0.),
            points: 1,
            density: -1.,
            compiled_quirks: false,
        }
    }
}

impl Gravity {
    /// The density of `ComputeF` for an element of density `loadable`.
    pub fn point_density(&self, loadable: f64) -> f64 {
        let keep = if self.compiled_quirks {
            self.density < 0.
        } else {
            self.density <= 0.
        };
        if keep {
            loadable
        } else {
            self.density
        }
    }

    /// Generalized load `Q` of `ChLoaderGravity` on a `ChElementTetraCorot_4`
    /// of reference volume `volume` and density `loadable_density`, one
    /// force per element node. `ComputeNF` uses `detJ = 6 V` and the linear
    /// shape functions (1 - u - v - w, u, v, w), so every order gives
    /// `rho g V / 4` per node up to rounding.
    pub fn tetra_forces(&self, volume: f64, loadable_density: f64) -> Result<[Vec3; 4], Error> {
        if !(self.acceleration.is_finite()
            && self.density.is_finite()
            && loadable_density.is_finite()
            && volume.is_finite()
            && volume > 0.)
        {
            return Err(Error::InvalidInput);
        }
        let rule = tetrahedron_rule(self.points).ok_or(Error::InvalidRule)?;
        let f = self.acceleration * self.point_density(loadable_density);
        let det = 6. * volume;
        let mut q = [Vec3::ZERO; 4];
        for &[u, v, w, weight] in rule {
            let n = [1. - u - v - w, u, v, w];
            let scale = det * weight * (1. / 6.);
            for (qi, ni) in q.iter_mut().zip(n) {
                *qi += f * ni * scale;
            }
        }
        finite(q)
    }
}

/// `ChLoaderPressure`: a pressure on a surface, acting against its outward
/// normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pressure {
    /// `SetPressure`, Pa. The C++ constructor leaves it uninitialized
    /// (ChLoaderPressure.h:34-35), so zero here is a choice.
    pub pressure: f64,
    /// `SetIntegrationPoints`: the order of the triangle rule, 1 to 5.
    pub points: usize,
    /// `SetStiff`: whether the solver differentiates the load. It does not
    /// change the load itself.
    pub stiff: bool,
    /// Use the normal of the node order, `(p1 - p0) x (p2 - p0)`, as the
    /// compiled `ChTetrahedronFace::ComputeNormal`. `ChElementTetraCorot_4`
    /// accepts both handednesses (its volume is an absolute value), and for
    /// an element with positive `det[p1 - p0, p2 - p0, p3 - p0]` that normal
    /// points into the element, against ChTetrahedronFace.h:30 and the
    /// outward normal that `ChLoadableUV::ComputeNormal` documents. Without
    /// the option the normal is turned away from the opposite node.
    /// `ChMeshFileLoader` builds TetGen elements left-handed; both normals
    /// agree on them until a step turns the element inside out.
    pub compiled_quirks: bool,
}

impl Default for Pressure {
    /// The defaults of the `ChLoaderPressure` constructor, with zero
    /// pressure.
    fn default() -> Self {
        Self {
            pressure: 0.,
            points: 1,
            stiff: false,
            compiled_quirks: false,
        }
    }
}

impl Pressure {
    /// Generalized load `Q` of `ChLoaderPressure` on face `face` (0 to 3) of a
    /// tetrahedron with current node positions `positions`, one force per
    /// element node; the node opposite the face gets none. The normal
    /// `ChTetrahedronFace::ComputeNormal` and `detJ`, twice the face area,
    /// follow the current positions. Both take the length of a vector as
    /// `ChVector3::Length`, the square root of its squared length, so a face
    /// whose edges are shorter than about 1e-77 m gives no load, as in C++.
    /// A face so large that its squared normal overflows is rejected.
    /// Chrono applies the face load to the three face nodes in the order of
    /// [`TETRA_FACE_NODES`].
    pub fn tetra_face_forces(&self, positions: [Vec3; 4], face: usize) -> Result<[Vec3; 4], Error> {
        let ids = *TETRA_FACE_NODES.get(face).ok_or(Error::InvalidInput)?;
        if !self.pressure.is_finite() || !positions.iter().all(|p| p.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let rule = triangle_rule(self.points).ok_or(Error::InvalidRule)?;
        let [p0, p1, p2] = ids.map(|i| positions[i]);
        let cross = (p1 - p0).cross(p2 - p0);
        // ChVector3::Length is sqrt(Dot), not hypot: the squared length of a
        // tiny face underflows. ChVector3::Normalize scales by the reciprocal
        // and turns a vector shorter than the smallest normal double into
        // (1, 0, 0); detJ then vanishes with the area.
        let length = cross.norm_squared().sqrt();
        let mut normal = if length < f64::MIN_POSITIVE {
            Vec3::X
        } else {
            cross * (1. / length)
        };
        let opposite = (0..4)
            .find(|i| !ids.contains(i))
            .map_or(p0, |i| positions[i]);
        if !self.compiled_quirks && normal.dot(opposite - p0) > 0. {
            normal = -normal;
        }
        let f = normal * -self.pressure;
        let det = (p2 - p0).cross(p1 - p0).norm_squared().sqrt();
        let mut q = [Vec3::ZERO; 4];
        for &[u, v, weight] in rule {
            let n = [1. - u - v, u, v];
            let scale = det * weight * (1. / 2.);
            for (&i, ni) in ids.iter().zip(n) {
                q[i] += f * ni * scale;
            }
        }
        finite(q)
    }
}

fn finite(q: [Vec3; 4]) -> Result<[Vec3; 4], Error> {
    if q.iter().all(|v| v.is_finite()) {
        Ok(q)
    } else {
        Err(Error::InvalidInput)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gravity_gives_a_quarter_of_the_weight_per_node() {
        let gravity = Gravity {
            acceleration: Vec3::new(1., -2., 3.),
            points: 4,
            ..Gravity::default()
        };
        for q in gravity.tetra_forces(0.5, 8.).unwrap() {
            assert!((q - Vec3::new(1., -2., 3.)).norm() < 1e-14, "{q:?}");
        }
    }

    #[test]
    fn zero_density_follows_the_header_unless_quirks_are_on() {
        let mut gravity = Gravity {
            density: 0.,
            ..Gravity::default()
        };
        assert_eq!(gravity.point_density(7.), 7.);
        assert_eq!(gravity.tetra_forces(1., 7.).unwrap()[0].y, -9.8 * 7. / 4.);
        gravity.compiled_quirks = true;
        assert_eq!(gravity.point_density(7.), 0.);
        assert_eq!(gravity.tetra_forces(1., 7.).unwrap(), [Vec3::ZERO; 4]);
        gravity.density = 3.;
        assert_eq!(gravity.point_density(7.), 3.);
    }

    #[test]
    fn pressure_pushes_against_the_outward_normal() {
        let unit = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
        let pressure = Pressure {
            pressure: 6.,
            ..Pressure::default()
        };
        // Face 3 is the base z = 0, area 1/2, outward normal -Z: 6 Pa
        // pushes each of its nodes by 1 N along +Z.
        let q = pressure.tetra_face_forces(unit, 3).unwrap();
        for (i, f) in q.into_iter().enumerate() {
            let expected = if i == 3 { 0. } else { 1. };
            assert!((f - Vec3::Z * expected).norm() < 1e-15, "{i}: {f:?}");
        }
        // The compiled normal of this right-handed element points inward.
        let compiled = Pressure {
            compiled_quirks: true,
            ..pressure
        };
        let pulled = compiled.tetra_face_forces(unit, 3).unwrap();
        assert!(q.iter().zip(pulled).all(|(a, b)| *a == -b));
        // Both agree on the left-handed mirror image.
        let mirrored = unit.map(|p| Vec3::new(p.x, p.y, -p.z));
        assert_eq!(
            pressure.tetra_face_forces(mirrored, 3).unwrap(),
            compiled.tetra_face_forces(mirrored, 3).unwrap()
        );
    }

    #[test]
    fn tiny_faces_keep_their_normal() {
        // ChVector3::Normalize falls back to (1, 0, 0) only below DBL_MIN.
        // A face of area 5e-21 m² still has its own normal: 6 Pa push each
        // node of the base by 1e-20 N along +Z. Edges of 1e-100 m give no
        // load, as the squared length underflows (fea-element-load.csv).
        let scale = 1e-10;
        let tiny = [
            Vec3::ZERO,
            Vec3::X * scale,
            Vec3::Y * scale,
            Vec3::Z * scale,
        ];
        let pressure = Pressure {
            pressure: 6.,
            ..Pressure::default()
        };
        let q = pressure.tetra_face_forces(tiny, 3).unwrap();
        for f in &q[..3] {
            assert!((*f - Vec3::Z * 1e-20).norm() < 1e-34, "{f:?}");
        }
        // The squared normal of 1e80 m edges overflows: C++ gives NaN.
        let huge = tiny.map(|p| p * 1e90);
        assert_eq!(
            pressure.tetra_face_forces(huge, 3),
            Err(Error::InvalidInput)
        );
    }

    #[test]
    fn rejects_bad_rules_faces_and_values() {
        let unit = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
        for points in [0, 6] {
            let gravity = Gravity {
                points,
                ..Gravity::default()
            };
            assert_eq!(gravity.tetra_forces(1., 1.), Err(Error::InvalidRule));
            let pressure = Pressure {
                points,
                ..Pressure::default()
            };
            assert_eq!(pressure.tetra_face_forces(unit, 0), Err(Error::InvalidRule));
        }
        let gravity = Gravity::default();
        for (volume, density) in [(0., 1.), (-1., 1.), (f64::NAN, 1.), (1., f64::INFINITY)] {
            assert_eq!(
                gravity.tetra_forces(volume, density),
                Err(Error::InvalidInput)
            );
        }
        let pressure = Pressure::default();
        assert_eq!(
            pressure.tetra_face_forces(unit, 4),
            Err(Error::InvalidInput)
        );
        let mut bad = unit;
        bad[1].x = f64::NAN;
        assert_eq!(pressure.tetra_face_forces(bad, 0), Err(Error::InvalidInput));
        let flat = [Vec3::ZERO, Vec3::X, Vec3::X * 2., Vec3::Z];
        assert_eq!(
            pressure.tetra_face_forces(flat, 3).unwrap(),
            [Vec3::ZERO; 4]
        );
    }
}
