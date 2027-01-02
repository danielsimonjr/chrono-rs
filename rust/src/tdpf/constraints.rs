//! Links between the bodies of a TDPF floating system, as `ChFsiSystemTDPF` couples them
//! with the added mass of `ChLoadHydrodynamics` in the Euler implicit linearized step:
//!
//! * the bilateral rows of the seven `ChLinkLock` types in [LockKind]
//!   (`ChLinkLock::UpdateState`: the Jacobians of the marker coordinates X, Y, Z and of the
//!   quaternion components E1, E2, E3 of the relative marker rotation in the seven state
//!   coordinates of each body, mapped to the velocity coordinates by `Transform_Cq_to_Cqw`),
//!   with the stabilization term `C / h` that `ChLinkLock::IntLoadConstraint_C` clamps at
//!   the recovery speed of the system (`ChSystem::SetMaxPenetrationRecoverySpeed`, 0.6 m/s
//!   by default);
//! * the three point coordinates and axis dot product of `ChLinkUniversal`, via [DirectLink];
//! * the force of `ChLinkTSDA` with a linear spring and damper
//!   (`F = P − k (l − l0) − c l̇ + stops(l)` along the line from point 2 to point 1, `ChLinkTSDA::ComputeQ`),
//!   or its registered YAML law (including tabulated curves and degressive damping),
//!   evaluated at the start of the step as the non-stiff link does.
//!
//! A body index of `None` is the fixed ground `ChBody` (origin, identity rotation). The
//! markers and the rest length come from the poses of the bodies when the links are set
//! (`ChLinkMarkers::Initialize` with absolute frames, `ChLinkTSDA::Initialize` with
//! absolute points). YAML springs override this length with `free_length` and can set
//! a signed preload `P` (zero by default) and the default bump and rebound curves of
//! `SpringForce::enable_stops`. Units: m, s, N, N/m, N·s/m.
use super::floating::FloatingBody;
use crate::joints::{DirectLink, DirectType};
use crate::math::{Frame, Quat, Vec3};
use crate::mbd_matrix::{gl, gl_times_q, star33, star44, Matrix, Matrix33};
use crate::rotation::raw_quat_matrix;
use crate::tsda::{ForceLaw, Response};

/// Largest number of links of one floating system.
pub const MAX_LINKS: usize = 64;

/// Constrained marker coordinates of a `ChLinkLock` type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LockKind {
    /// `ChLinkLockLock`: X, Y, Z, E1, E2, E3.
    Lock,
    /// `ChLinkLockRevolute`: X, Y, Z, E1, E2 (free about marker Z).
    Revolute,
    /// `ChLinkLockPrismatic`: X, Y, E1, E2, E3 (free along marker Z).
    Prismatic,
    /// `ChLinkLockSpherical`: X, Y, Z.
    Spherical,
    /// `ChLinkLockCylindrical`: X, Y, E1, E2.
    Cylindrical,
    /// `ChLinkLockPointLine`: Y, Z (free along marker X).
    PointLine,
    /// `ChLinkLockPointPlane`: Z (free in the marker XY plane).
    PointPlane,
}

impl LockKind {
    /// `ChLinkLock::BuildLinkType`: active X, Y, Z, E0, E1, E2, E3.
    fn mask(self) -> [bool; 7] {
        match self {
            Self::Lock => [true, true, true, false, true, true, true],
            Self::Revolute => [true, true, true, false, true, true, false],
            Self::Prismatic => [true, true, false, false, true, true, true],
            Self::Spherical => [true, true, true, false, false, false, false],
            Self::Cylindrical => [true, true, false, false, true, true, false],
            Self::PointLine => [false, true, true, false, false, false, false],
            Self::PointPlane => [false, false, true, false, false, false, false],
        }
    }
}

/// One link of a floating system. Frames and points are absolute at the current poses.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FloatingLink {
    /// `ChLinkLock::Initialize(body1, body2, false, frame1, frame2)`.
    Lock {
        kind: LockKind,
        body1: Option<usize>,
        body2: Option<usize>,
        frame1: Frame,
        frame2: Frame,
    },
    /// `ChLinkUniversal::Initialize`. Frame 1 X and frame 2 Y are perpendicular.
    Universal {
        body1: Option<usize>,
        body2: Option<usize>,
        frame1: Frame,
        frame2: Frame,
    },
    /// `ChLinkTSDA::Initialize(body1, body2, false, point1, point2)` with the automatic
    /// rest length, `SetSpringCoefficient(stiffness)` and `SetDampingCoefficient(damping)`.
    Spring {
        body1: Option<usize>,
        body2: Option<usize>,
        point1: Vec3,
        point2: Vec3,
        stiffness: f64,
        damping: f64,
    },
}

/// A link with its markers in body coordinates.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Compiled {
    Universal {
        bodies: [Option<usize>; 2],
        link: Box<DirectLink>,
    },
    Lock {
        mask: [bool; 7],
        bodies: [Option<usize>; 2],
        positions: [Vec3; 2],
        rotations: [Quat; 2],
    },
    Spring {
        bodies: [Option<usize>; 2],
        points: [Vec3; 2],
        law: Box<ForceLaw>,
    },
}

/// Pose and velocity of a body or of the ground: position, rotation, absolute velocity
/// and angular velocity in body axes.
#[derive(Clone, Copy)]
struct Pose {
    p: Vec3,
    q: Quat,
    v: Vec3,
    w: Vec3,
}

fn pose(bodies: &[FloatingBody], index: Option<usize>) -> Pose {
    match index.and_then(|i| bodies.get(i)) {
        Some(b) => Pose {
            p: b.position,
            q: b.rotation,
            v: b.velocity,
            w: b.angular_velocity,
        },
        None => Pose {
            p: Vec3::ZERO,
            q: Quat::IDENTITY,
            v: Vec3::ZERO,
            w: Vec3::ZERO,
        },
    }
}

fn body_frames(bodies: &[FloatingBody], ends: [Option<usize>; 2]) -> [Frame; 2] {
    ends.map(|i| {
        let b = pose(bodies, i);
        Frame::new(b.p, b.q)
    })
}

/// The rotation matrix of `q` (`ChMatrix33(q)`).
fn rot(q: Quat) -> Matrix33 {
    Matrix(raw_quat_matrix(q))
}

/// `Transform_Cq_to_Cqw` for one row of four quaternion derivatives of the body at `q`.
fn to_w(cq: [f64; 4], q: Quat) -> [f64; 3] {
    let [w, x, y, z] = cq;
    let v = gl_times_q(q, Quat::new(w, x, y, z)) * 0.25;
    [v.x, v.y, v.z]
}

/// `ChFrameMoving::PointSpeedLocalToParent` with `q̇ = ½ q ⊗ (0, w)` of `SetAngVelLocal`.
fn point_speed(b: Pose, local: Vec3) -> Vec3 {
    let qdt = b.q * Quat::from_scalar_vector(0., b.w);
    let qdt = Quat::new(qdt.w * 0.5, qdt.x * 0.5, qdt.y * 0.5, qdt.z * 0.5);
    b.v + (qdt * Quat::from_scalar_vector(0., local) * b.q.conjugate()).vector() * 2.
}

fn length(v: Vec3) -> f64 {
    v.norm_squared().sqrt()
}

/// The markers of `links` at the poses of `bodies`. `Err` for an index out of range, a link
/// of a body to itself or of ground to ground, a rotation that is not a unit quaternion, a
/// spring of zero length or nonfinite input.
pub(super) fn compile(
    links: &[FloatingLink],
    bodies: &[FloatingBody],
    springs: Option<&[&ForceLaw]>,
) -> Result<Vec<Compiled>, String> {
    if links.len() > MAX_LINKS {
        return Err(format!("{} links, at most {MAX_LINKS}", links.len()));
    }
    if let Some(laws) = springs {
        if laws.len()
            != links
                .iter()
                .filter(|l| matches!(l, FloatingLink::Spring { .. }))
                .count()
        {
            return Err("expected one force law per spring".into());
        }
    }
    let mut laws = springs.unwrap_or_default().iter().copied();
    let local = |index: Option<usize>, point: Vec3| {
        let b = pose(bodies, index);
        rot(b.q).transpose() * (point - b.p)
    };
    let check = |k: usize, a: Option<usize>, b: Option<usize>| {
        if a.is_some_and(|i| i >= bodies.len()) || b.is_some_and(|i| i >= bodies.len()) {
            return Err(format!("link {k}: body index out of range"));
        }
        if a == b {
            return Err(format!("link {k}: both ends on the same body"));
        }
        Ok([a, b])
    };
    links
        .iter()
        .enumerate()
        .map(|(k, link)| match *link {
            FloatingLink::Lock {
                kind,
                body1,
                body2,
                frame1,
                frame2,
            } => {
                let bodies2 = check(k, body1, body2)?;
                let frames = [frame1, frame2];
                if !frames.iter().all(|f| {
                    f.position.is_finite()
                        && f.rotation.is_finite()
                        && (f.rotation.norm() - 1.).abs() <= 1e-9
                }) {
                    return Err(format!(
                        "link {k}: frames need finite positions and unit rotations"
                    ));
                }
                let positions = [local(body1, frame1.position), local(body2, frame2.position)];
                let rotations = [
                    pose(bodies, body1).q.conjugate() * frame1.rotation,
                    pose(bodies, body2).q.conjugate() * frame2.rotation,
                ];
                Ok(Compiled::Lock {
                    mask: kind.mask(),
                    bodies: bodies2,
                    positions,
                    rotations,
                })
            }
            FloatingLink::Universal {
                body1,
                body2,
                frame1,
                frame2,
            } => {
                let ends = check(k, body1, body2)?;
                let link = DirectLink::from_frames(
                    DirectType::Universal,
                    body_frames(bodies, ends),
                    false,
                    [frame1, frame2],
                )
                .ok_or_else(|| format!("link {k}: invalid universal joint frame"))?;
                Ok(Compiled::Universal {
                    bodies: ends,
                    link: Box::new(link),
                })
            }
            FloatingLink::Spring {
                body1,
                body2,
                point1,
                point2,
                stiffness,
                damping,
            } => {
                let bodies2 = check(k, body1, body2)?;
                if !(point1.is_finite()
                    && point2.is_finite()
                    && stiffness.is_finite()
                    && damping.is_finite())
                {
                    return Err(format!("link {k}: points and coefficients must be finite"));
                }
                let rest = length(point1 - point2);
                if rest == 0. {
                    return Err(format!("link {k}: the spring has zero length"));
                }
                Ok(Compiled::Spring {
                    bodies: bodies2,
                    points: [local(body1, point1), local(body2, point2)],
                    law: Box::new(laws.next().cloned().unwrap_or(ForceLaw {
                        rest_length: rest,
                        preload: 0.,
                        spring: Response::Linear(stiffness),
                        damper: Response::Linear(damping),
                        stops: None,
                        stop_curves: None,
                    })),
                })
            }
        })
        .collect()
}

/// Constraint rows at the poses of `bodies`: each row has `6 N` velocity coefficients and
/// the right side `−clamp(C / h, ±recovery)` of `Cq v = −Qc`.
pub(super) fn rows(
    links: &[Compiled],
    bodies: &[FloatingBody],
    h: f64,
    recovery: f64,
) -> Option<(Vec<Vec<f64>>, Vec<f64>)> {
    let n6 = 6 * bodies.len();
    let (mut cq, mut rhs) = (Vec::new(), Vec::new());
    for link in links {
        if let Compiled::Universal { bodies: ends, link } = link {
            // Reuse ChLinkUniversal's world translation rows and axis dot product.
            let mut joint = link.as_ref().clone();
            joint.update(body_frames(bodies, *ends))?;
            for blocks in joint.jacobians() {
                let mut row = vec![0.; n6];
                for (end, block) in ends.iter().zip(blocks.as_chunks::<6>().0) {
                    if let Some(i) = *end {
                        row[6 * i..6 * i + 6].copy_from_slice(block);
                    }
                }
                cq.push(row);
            }
            rhs.extend(
                joint
                    .int_load_constraint_c(1. / h, true, recovery)
                    .into_iter()
                    .map(|c| -c),
            );
            continue;
        }
        let Compiled::Lock {
            mask,
            bodies: [i1, i2],
            positions: [p1, p2],
            rotations: [qm1, qm2],
        } = link
        else {
            continue;
        };
        let (b1, b2) = (pose(bodies, *i1), pose(bodies, *i2));
        let (r1, r2, rm2) = (rot(b1.q), rot(b2.q), rot(*qm2));
        let pqw = (b1.p + r1 * *p1) - (b2.p + r2 * *p2);
        let (gl1, gl2) = (gl(b1.q), gl(b2.q));
        let cqxt = rm2.transpose() * r2.transpose();
        let neg = Matrix(cqxt.0.map(|row| row.map(|v| -v)));
        let rot1 = neg * r1 * star33(*p1) * gl1;
        let rot2a = cqxt * r2 * star33(*p2) * gl2;
        let rot2b = rm2.transpose() * star33(r2.transpose() * pqw) * gl2;
        let q1r = star44(qm2.conjugate() * b2.q.conjugate()) * star44(*qm1).semi_transpose();
        let q2r = star44(qm2.conjugate()) * star44(b1.q * *qm1).semi_transpose().semi_negate();
        let rel_pos = rm2.transpose() * (r2.transpose() * pqw);
        let rel_rot = qm2.conjugate() * (b2.q.conjugate() * (b1.q * *qm1));
        let c = [
            rel_pos.x, rel_pos.y, rel_pos.z, rel_rot.w, rel_rot.x, rel_rot.y, rel_rot.z,
        ];
        for (k, _) in mask.iter().enumerate().filter(|(_, &on)| on) {
            let mut row = vec![0.; n6];
            // Rows 0-2: translation block and quaternion block; rows 3-6: quaternion block only.
            let (t1, w1, t2, w2) = if k < 3 {
                let rot2: [f64; 4] = std::array::from_fn(|j| rot2a.0[k][j] + rot2b.0[k][j]);
                (cqxt.0[k], to_w(rot1.0[k], b1.q), neg.0[k], to_w(rot2, b2.q))
            } else {
                (
                    [0.; 3],
                    to_w(q1r.0[k - 3], b1.q),
                    [0.; 3],
                    to_w(q2r.0[k - 3], b2.q),
                )
            };
            for (index, t, w) in [(*i1, t1, w1), (*i2, t2, w2)] {
                if let Some(i) = index {
                    row[6 * i..6 * i + 3].copy_from_slice(&t);
                    row[6 * i + 3..6 * i + 6].copy_from_slice(&w);
                }
            }
            cq.push(row);
            rhs.push(-((1. / h) * c[k]).clamp(-recovery, recovery));
        }
    }
    Some((cq, rhs))
}

/// Adds the forces of the springs at the states of `bodies` to `f` (`6 N`: force, then
/// torque in body axes, per body).
pub(super) fn spring_forces(links: &[Compiled], bodies: &[FloatingBody], f: &mut [f64]) {
    for link in links {
        let Compiled::Spring {
            bodies: [i1, i2],
            points: [l1, l2],
            law,
        } = link
        else {
            continue;
        };
        let (b1, b2) = (pose(bodies, *i1), pose(bodies, *i2));
        let (r1, r2) = (rot(b1.q), rot(b2.q));
        let (a1, a2) = (b1.p + r1 * *l1, b2.p + r2 * *l2);
        let (s1, s2) = (point_speed(b1, *l1), point_speed(b2, *l2));
        let d = a1 - a2;
        let l = length(d);
        let dir = d * (1. / l);
        let force = law.force(l, dir.dot(s1 - s2));
        let cf = dir * force;
        for (index, b, r, a, sign) in [(*i1, b1, r1, a1, 1.), (*i2, b2, r2, a2, -1.)] {
            if let Some(i) = index {
                let applied = cf * sign;
                let torque = r.transpose() * (a - b.p).cross(applied);
                for (slot, v) in f[6 * i..6 * i + 6].iter_mut().zip([
                    applied.x, applied.y, applied.z, torque.x, torque.y, torque.z,
                ]) {
                    *slot += v;
                }
            }
        }
    }
}
