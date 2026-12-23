// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The rows that the `ChLinkLock` family injects into the system descriptor
//! of a multicore system: `ChSystemMulticore::UpdateLinks` calls
//! `ChLinkLock::Update` (`UpdateRelMarkerCoords`, `UpdateState`,
//! `UpdateCqw` with `Transform_Cq_to_Cqw`), `ConstraintsBiReset`,
//! `ConstraintsBiLoad_C` with 1/step, `bilateral_clamp_speed` and
//! `clamp_bilaterals`, `ConstraintsBiLoad_Ct` and
//! `LoadConstraintJacobians`, and `ChConstraintBilateral` reads each
//! active `ChConstraintTwoBodies` as a [`BilateralRow`].
//!
//! Each link holds two `ChMarker` frames, marker 1 on C++ body 1 and
//! marker 2 (the main marker, whose axes measure the constraint) on C++
//! body 2, in the body frames; the markers are rigid on their bodies (no
//! marker motion functions), so `Ct` is zero. The arithmetic follows the
//! compiled Eigen expressions operation by operation. Lengths in m, angles
//! as quaternion components, the right-hand side in m/s (rad/s for the
//! rotation rows, which hold quaternion components divided by the step).

use super::constraints::BilateralRow;
use super::system::RigidBody;
use crate::joints::{Joint, Rotation};
use crate::math::{Quat, Vec3};
use crate::mbd_matrix::{
    eigen_mul, eigen_mul44, eigen_mul_packed, gl, star33, star44, Matrix, Matrix33, Matrix34,
};

/// Largest number of links of one system.
pub const MAX_LINKS: usize = 4096;

/// The `ChLinkLock` subclasses by their lock mask (X, Y, Z, E0, E1, E2,
/// E3 of `BuildLink`; E0 is never locked).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LockKind {
    /// `ChLinkLockLock`: X, Y, Z, E1, E2, E3.
    Lock,
    /// `ChLinkLockSpherical`: X, Y, Z.
    Spherical,
    /// `ChLinkLockPointPlane`: Z.
    PointPlane,
    /// `ChLinkLockPointLine`: Y, Z.
    PointLine,
    /// `ChLinkLockRevolute`: X, Y, Z, E1, E2 (free about marker Z).
    Revolute,
    /// `ChLinkLockCylindrical`: X, Y, E1, E2.
    Cylindrical,
    /// `ChLinkLockPrismatic`: X, Y, E1, E2, E3 (free along marker Z).
    Prismatic,
    /// `ChLinkLockPlanar` (PLANEPLANE): Z, E1, E2.
    Planar,
    /// `ChLinkLockOldham`: Z, E1, E2, E3.
    Oldham,
    /// `ChLinkLockAlign`: E1, E2, E3.
    Align,
    /// `ChLinkLockParallel`: E1, E2.
    Parallel,
    /// `ChLinkLockPerpend`: E1, E3.
    Perpend,
    /// `ChLinkLockRevolutePrismatic`: Y, Z, E1, E2.
    RevolutePrismatic,
}

impl LockKind {
    /// The `BuildLink` flags X, Y, Z, E1, E2, E3 (E0 is free for all).
    pub fn mask(self) -> [bool; 6] {
        let (t, f) = (true, false);
        match self {
            Self::Lock => [t, t, t, t, t, t],
            Self::Spherical => [t, t, t, f, f, f],
            Self::PointPlane => [f, f, t, f, f, f],
            Self::PointLine => [f, t, t, f, f, f],
            Self::Revolute => [t, t, t, t, t, f],
            Self::Cylindrical => [t, t, f, t, t, f],
            Self::Prismatic => [t, t, f, t, t, t],
            Self::Planar => [f, f, t, t, t, f],
            Self::Oldham => [f, f, t, t, t, t],
            Self::Align => [f, f, f, t, t, t],
            Self::Parallel => [f, f, f, t, t, f],
            Self::Perpend => [f, f, f, t, f, t],
            Self::RevolutePrismatic => [f, t, t, t, t, f],
        }
    }

    /// Number of rows that the link injects.
    pub fn rows(self) -> usize {
        self.mask().iter().filter(|&&m| m).count()
    }
}

/// A frame of a marker in the frame of its body: position (m) and rotation
/// (the quaternion as stored, not normalized).
pub type MarkerFrame = (Vec3, Quat);

/// One `ChLinkLock` between C++ body 1 (`bodies[0]`, marker 1) and C++ body
/// 2 (`bodies[1]`, marker 2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkLock {
    kind: LockKind,
    bodies: [usize; 2],
    markers: [MarkerFrame; 2],
}

// ChQuaternion::Cross in its operation order.
fn cross_q(a: Quat, b: Quat) -> Quat {
    Quat::new(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w - a.z * b.y + a.y * b.z,
        a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        a.w * b.z + a.z * b.w - a.y * b.x + a.x * b.y,
    )
}

fn conj(q: Quat) -> Quat {
    Quat::new(q.w, -q.x, -q.y, -q.z)
}

// ChMatrix33::SetFromQuaternion.
fn rot_mat(q: Quat) -> Matrix33 {
    Matrix(crate::rotation::raw_quat_matrix(q))
}

fn unit(q: Quat) -> bool {
    let n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    q.is_finite() && (n - 1.).abs() <= 1e-9
}

// Transform_Cq_to_Cqw_row: the four quaternion columns times Gl^T, summed
// in column order from zero, times 1/4.
fn to_cqw(cq: [f64; 4], gl: &Matrix34) -> Vec3 {
    let c = |r: usize| {
        let mut sum = 0.;
        for (col, x) in cq.iter().enumerate() {
            sum += x * gl.0[r][col];
        }
        sum * 0.25
    };
    Vec3::new(c(0), c(1), c(2))
}

impl LinkLock {
    /// `Initialize(body1, body2, false, frame1, frame2)` of `ChLinkMarkers`:
    /// each marker at an absolute frame (position in m, unit rotation),
    /// stored in its body frame as `ImposeAbsoluteTransform` does it
    /// (`TransformPointParentToLocal` and the conjugate body rotation times
    /// the frame rotation). `None` for a body index out of range, one body
    /// twice, a non-finite position or a rotation that is not a unit
    /// quaternion.
    pub fn initialize(
        kind: LockKind,
        body1: usize,
        body2: usize,
        frame1: MarkerFrame,
        frame2: MarkerFrame,
        bodies: &[RigidBody],
    ) -> Option<Self> {
        if body1 == body2 {
            return None;
        }
        let local = |b: &RigidBody, (p, q): MarkerFrame| -> Option<MarkerFrame> {
            if !p.is_finite() || !unit(q) {
                return None;
            }
            let r = rot_mat(b.rotation()).transpose();
            Some((r * (p - b.position()), cross_q(conj(b.rotation()), q)))
        };
        let markers = [
            local(bodies.get(body1)?, frame1)?,
            local(bodies.get(body2)?, frame2)?,
        ];
        Self::from_markers(kind, [body1, body2], markers)
    }

    /// A link from marker frames already given in the body frames. `None`
    /// for one body twice or a non-finite or zero marker.
    pub fn from_markers(
        kind: LockKind,
        bodies: [usize; 2],
        markers: [MarkerFrame; 2],
    ) -> Option<Self> {
        let ok = bodies[0] != bodies[1]
            && markers
                .iter()
                .all(|(p, q)| p.is_finite() && q.is_finite() && q.norm() > 0.);
        ok.then_some(Self {
            kind,
            bodies,
            markers,
        })
    }

    /// The `ChLinkLock` of a joint of [`crate::joints`]: an anchored joint
    /// with the marker rotations of `ChLinkLockSpherical`
    /// ([`Rotation::LockSpherical`]), `ChLinkLockRevolute`
    /// ([`Rotation::LockRevolute`]) or `ChLinkLockLock`
    /// ([`Rotation::LockFixed`]); body A is C++ body 1. The marker frames
    /// are the ones the joint stored, rounded as that module rounds them.
    /// `None` for any other joint.
    pub fn from_joint(joint: &Joint) -> Option<Self> {
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation,
        } = *joint
        else {
            return None;
        };
        let (kind, qa, qb) = match rotation {
            Rotation::LockSpherical { marker_b } => (LockKind::Spherical, Quat::IDENTITY, marker_b),
            Rotation::LockRevolute { marker_a, marker_b } => {
                (LockKind::Revolute, marker_a, marker_b)
            }
            Rotation::LockFixed { marker_a, marker_b } => (LockKind::Lock, marker_a, marker_b),
            _ => return None,
        };
        Self::from_markers(kind, [a, b], [(local_a, qa), (local_b, qb)])
    }

    pub fn kind(&self) -> LockKind {
        self.kind
    }

    /// C++ body 1 and body 2.
    pub fn bodies(&self) -> [usize; 2] {
        self.bodies
    }

    /// Marker 1 and marker 2 in the frames of their bodies.
    pub fn markers(&self) -> [MarkerFrame; 2] {
        self.markers
    }

    /// The active rows at the current poses of `bodies`, in mask order, as
    /// `UpdateLinks` leaves them for a step of `dt` (s): `Cq_a` and `Cq_b`
    /// of `Cqw1` and `Cqw2` and the right-hand side 1/dt C, clamped to
    /// ± `clamp_speed` (m/s) when `clamp`. `None` for a body index out of
    /// range or a non-finite row.
    pub fn rows(
        &self,
        bodies: &[RigidBody],
        dt: f64,
        clamp_speed: f64,
        clamp: bool,
        out: &mut Vec<BilateralRow>,
    ) -> Option<()> {
        let [i1, i2] = self.bodies;
        let (b1, b2) = (bodies.get(i1)?, bodies.get(i2)?);
        let [(p1, q1), (p2, q2)] = self.markers;
        let (qb1, qb2) = (b1.rotation(), b2.rotation());
        let (r1, r2) = (rot_mat(qb1), rot_mat(qb2));
        let m2 = rot_mat(q2);
        // ChMarker::UpdateState and UpdateRelMarkerCoords.
        let abs1 = b1.position() + r1 * p1;
        let abs2 = b2.position() + r2 * p2;
        let pqw = abs1 - abs2;
        let local = r2.transpose() * pqw;
        let rel_pos = m2.transpose() * local;
        let rel_rot = cross_q(conj(q2), cross_q(conj(qb2), cross_q(qb1, q1)));

        // UpdateState: the complete Jacobians Cq1_temp and Cq2_temp.
        let (gl1, gl2) = (gl(qb1), gl(qb2));
        let cqx_t = eigen_mul(m2.transpose(), r2.transpose());
        let neg = |m: Matrix33| Matrix(m.0.map(|r| r.map(|x| -x)));
        let cq1_rot3 = eigen_mul(eigen_mul(eigen_mul(neg(cqx_t), r1), star33(p1)), gl1);
        // The second term of this sum: rows 0 and 1 of its last product in
        // Eigen packets (`eigen_mul_packed`).
        let mut cq2_rot3 = eigen_mul(eigen_mul(eigen_mul(cqx_t, r2), star33(p2)), gl2);
        let extra = eigen_mul_packed(eigen_mul(m2.transpose(), star33(local)), gl2);
        for (x, y) in cq2_rot3
            .0
            .iter_mut()
            .flatten()
            .zip(extra.0.iter().flatten())
        {
            *x += y;
        }
        let cq1_rot4 = eigen_mul44(
            star44(cross_q(conj(q2), conj(qb2))),
            star44(q1).semi_transpose(),
        );
        let cq2_rot4 = eigen_mul44(
            star44(conj(q2)),
            star44(cross_q(qb1, q1)).semi_transpose().semi_negate(),
        );

        let factor = 1. / dt;
        let mask = self.kind.mask();
        let values = [
            rel_pos.x, rel_pos.y, rel_pos.z, rel_rot.x, rel_rot.y, rel_rot.z,
        ];
        let start = out.len();
        for (i, &active) in mask.iter().enumerate() {
            if !active {
                continue;
            }
            let (lin, ang1, ang2) = if i < 3 {
                let lin = Vec3::new(cqx_t.0[i][0], cqx_t.0[i][1], cqx_t.0[i][2]);
                (
                    lin,
                    to_cqw(cq1_rot3.0[i], &gl1),
                    to_cqw(cq2_rot3.0[i], &gl2),
                )
            } else {
                // Rows 1 to 3 of the 4 × 4 blocks: E1, E2, E3.
                (
                    Vec3::ZERO,
                    to_cqw(cq1_rot4.0[i - 2], &gl1),
                    to_cqw(cq2_rot4.0[i - 2], &gl2),
                )
            };
            let c = factor * values[i];
            let c = if clamp {
                c.max(-clamp_speed).min(clamp_speed)
            } else {
                c
            };
            // ConstraintsBiReset, BiLoad_C, BiLoad_Ct (Ct = 0).
            let rhs = 0. + c + 0.;
            let lin2 = Vec3::new(-lin.x, -lin.y, -lin.z);
            out.push(BilateralRow {
                bodies: [i1, i2],
                jacobian: [
                    [lin.x, lin.y, lin.z, ang1.x, ang1.y, ang1.z],
                    [lin2.x, lin2.y, lin2.z, ang2.x, ang2.y, ang2.z],
                ],
                rhs,
            });
        }
        let ok = out[start..]
            .iter()
            .all(|r| r.rhs.is_finite() && r.jacobian.iter().flatten().all(|v| v.is_finite()));
        if !ok {
            out.truncate(start);
        }
        ok.then_some(())
    }
}

/// The rows of all `links` in order, as the system descriptor holds them
/// after `UpdateLinks` (see [`LinkLock::rows`]). `None` for more than
/// [`MAX_LINKS`] links or any link that [`LinkLock::rows`] refuses.
pub fn link_rows(
    links: &[LinkLock],
    bodies: &[RigidBody],
    dt: f64,
    clamp_speed: f64,
    clamp: bool,
) -> Option<Vec<BilateralRow>> {
    if links.len() > MAX_LINKS || !(dt.is_finite() && dt > 0.) || clamp_speed.is_nan() {
        return None;
    }
    let mut out = Vec::with_capacity(links.iter().map(|l| l.kind.rows()).sum());
    for link in links {
        link.rows(bodies, dt, clamp_speed, clamp, &mut out)?;
    }
    Some(out)
}
