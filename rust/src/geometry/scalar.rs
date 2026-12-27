/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2008 Erwin Coumans  http://continuousphysics.com/Bullet/

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the
use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not
claim that you wrote the original software. If you use this software in a
product, an acknowledgment in the product documentation would be appreciated
but is not required.
2. Altered source versions must be plainly marked as such, and must not be
misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

//! Altered Rust scalar vector arithmetic shared by Bullet-compatible collision routines.
use super::{path_shapes::PathShape, smooth_shapes::Smooth};
use crate::math::{Frame, Vec3};

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct V(pub(super) f32, pub(super) f32, pub(super) f32);
impl std::ops::Add for V {
    type Output = Self;
    fn add(self, v: Self) -> Self {
        V(self.0 + v.0, self.1 + v.1, self.2 + v.2)
    }
}

impl std::ops::Sub for V {
    type Output = Self;
    fn sub(self, v: Self) -> Self {
        V(self.0 - v.0, self.1 - v.1, self.2 - v.2)
    }
}

impl std::ops::Neg for V {
    type Output = Self;
    fn neg(self) -> Self {
        V(-self.0, -self.1, -self.2)
    }
}

impl std::ops::Mul<f32> for V {
    type Output = Self;
    fn mul(self, t: f32) -> Self {
        V(self.0 * t, self.1 * t, self.2 * t)
    }
}

impl V {
    pub(super) fn narrow(p: Vec3) -> Self {
        V(p.x as f32, p.y as f32, p.z as f32)
    }
    pub(super) fn dot(self, v: V) -> f32 {
        self.0 * v.0 + self.1 * v.1 + self.2 * v.2
    }
    pub(super) fn cross(self, v: V) -> V {
        V(
            self.1 * v.2 - self.2 * v.1,
            self.2 * v.0 - self.0 * v.2,
            self.0 * v.1 - self.1 * v.0,
        )
    }
    pub(super) fn sq(self) -> f32 {
        self.dot(self)
    }
    pub(super) fn len(self) -> f32 {
        self.sq().sqrt()
    }
    pub(super) fn unit(self) -> V {
        self * self.len().recip()
    }
}

#[derive(Clone, Copy)]
pub(super) enum Core<'a> {
    Triangle([V; 3]),
    Sphere,
    Capsule {
        half_height: f32,
    },
    Box(V),
    Cylinder {
        radius: f32,
        half_height: f32,
    },
    /// The points of a cbtConvexHullShape.
    Hull(&'a [V]),
    /// The corners of the faces of a cbtConvexTriangleMeshShape.
    Faces(&'a [V]),
    Smooth(Smooth),
    /// A piece of a 2D path, which collides only with other pieces.
    Path(PathShape),
}

impl Core<'_> {
    pub(super) fn support(self, d: V) -> V {
        let sign = |x: f32, y: f32| if x >= 0. { y } else { -y };
        match self {
            Self::Triangle([mut p, b, c]) => {
                // cbtChTriangleShape selects the last tied vertex.
                for q in [b, c] {
                    if q.dot(d) >= p.dot(d) {
                        p = q;
                    }
                }
                p
            }
            Self::Sphere => V::default(),
            Self::Hull(points) => {
                // cbtVector3::maxDot keeps the first of equal products.
                let mut best = f32::NEG_INFINITY;
                let mut p = V::default();
                for &q in points {
                    let value = q.dot(d);
                    if value > best {
                        (best, p) = (value, q);
                    }
                }
                p
            }
            Self::Faces(points) => {
                // The compiled class normalizes the direction first.
                let square = d.sq();
                let n = if square < 1e-4 {
                    V(1., 0., 0.)
                } else {
                    d * (1. / square.sqrt())
                };
                Core::Hull(points).support(n)
            }
            Self::Smooth(shape) => shape.support(d),
            // No algorithm asks for it.
            Self::Path(_) => V::default(),
            Self::Capsule { half_height } => {
                // Nonvirtual Bullet support normalizes before comparing
                // endpoints. Tiny directions become +X, and ties choose +Z.
                let z = if d.sq() < f32::EPSILON * f32::EPSILON {
                    0.
                } else {
                    d.unit().2 * half_height
                };
                V(0., 0., sign(z, half_height))
            }
            Self::Box(h) => V(sign(d.0, h.0), sign(d.1, h.1), sign(d.2, h.2)),
            Self::Cylinder {
                radius,
                half_height,
            } => {
                // CylinderLocalSupportZ picks the positive X rim on axial
                // queries, and the upper cap if the axial component is zero.
                let z = sign(d.2, half_height);
                let length = (d.0 * d.0 + d.1 * d.1).sqrt();
                if length == 0. {
                    V(radius, 0., z)
                } else {
                    let scale = radius / length;
                    V(d.0 * scale, d.1 * scale, z)
                }
            }
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct Transform {
    pub(super) origin: V,
    pub(super) rows: [V; 3],
}

impl Transform {
    pub(super) fn new(frame: Frame) -> Option<Self> {
        let q = frame.rotation;
        if !q.is_finite() || (q.norm() - 1.).abs() > 1e-9 {
            return None;
        }
        // ChCollisionModelBullet::SyncPosition casts ChMatrix33 entries
        // individually. Even a tiny difference matters at a zero threshold.
        let (w, x, y, z) = (q.w, q.x, q.y, q.z);
        let rows = [
            Vec3::new(
                2. * (w * w + x * x) - 1.,
                2. * (x * y - w * z),
                2. * (x * z + w * y),
            ),
            Vec3::new(
                2. * (x * y + w * z),
                2. * (w * w + y * y) - 1.,
                2. * (y * z - w * x),
            ),
            Vec3::new(
                2. * (x * z - w * y),
                2. * (y * z + w * x),
                2. * (w * w + z * z) - 1.,
            ),
        ]
        .map(V::narrow);
        Some(Self {
            origin: V::narrow(frame.position),
            rows,
        })
    }

    // Pose of a compound child in the pose `child` of this collision object.
    // cbtTransformCH rounds the quaternion of the child, and
    // cbtMatrix3x3::setRotation gives its matrix in scalar precision. The
    // world pose is the scalar product of the two (cbtTransform::operator*).
    pub(super) fn compound_child(&self, child: Frame) -> Option<Self> {
        let q = child.rotation;
        if !q.is_finite() || (q.norm() - 1.).abs() > 1e-9 {
            return None;
        }
        let [w, x, y, z] = [q.w, q.x, q.y, q.z].map(|c| c as f32);
        let s = 2. / (x * x + y * y + z * z + w * w);
        let (xs, ys, zs) = (x * s, y * s, z * s);
        let (wx, wy, wz) = (w * xs, w * ys, w * zs);
        let (xx, xy, xz) = (x * xs, x * ys, x * zs);
        let (yy, yz, zz) = (y * ys, y * zs, z * zs);
        let a = V(1. - (yy + zz), xy - wz, xz + wy);
        let b = V(xy + wz, 1. - (xx + zz), yz - wx);
        let c = V(xz - wy, yz + wx, 1. - (xx + yy));
        Some(Self {
            origin: self.apply(V::narrow(child.position)),
            rows: self.rows.map(|r| a * r.0 + b * r.1 + c * r.2),
        })
    }

    // Match cbtTransform::inverse() * other, including the rounding of
    // each rotated origin before addition.
    pub(super) fn inverse_product(&self, other: &Self) -> Self {
        let [x, y, z] = self.rows;
        let [a, b, c] = other.rows;
        Self {
            origin: self.inverse_rotate(other.origin) + self.inverse_rotate(-self.origin),
            rows: [
                a * x.0 + b * y.0 + c * z.0,
                a * x.1 + b * y.1 + c * z.1,
                a * x.2 + b * y.2 + c * z.2,
            ],
        }
    }

    pub(super) fn world(&self, local: Vec3) -> V {
        self.apply(V::narrow(local))
    }
    pub(super) fn apply(&self, v: V) -> V {
        let [x, y, z] = self.rows;
        V(x.dot(v), y.dot(v), z.dot(v)) + self.origin
    }

    pub(super) fn local(&self, world: Vec3) -> V {
        self.inverse_rotate(V::narrow(world) - self.origin)
    }
    pub(super) fn inverse_rotate(&self, v: V) -> V {
        let [x, y, z] = self.rows;
        x * v.0 + y * v.1 + z * v.2
    }
}

impl V {
    pub(super) fn widened(self) -> Vec3 {
        Vec3::new(self.0.into(), self.1.into(), self.2.into())
    }
}
