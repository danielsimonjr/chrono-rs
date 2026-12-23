//! Links between the bodies of a TDPF floating system, as `ChFsiSystemTDPF` couples them
//! with the added mass of `ChLoadHydrodynamics` in the Euler implicit linearized step:
//!
//! * the bilateral rows of `ChLinkLockLock`, `ChLinkLockRevolute` and `ChLinkLockPrismatic`
//!   (`ChLinkLock::UpdateState`: the Jacobians of the marker coordinates X, Y, Z and of the
//!   quaternion components E1, E2, E3 of the relative marker rotation in the seven state
//!   coordinates of each body, mapped to the velocity coordinates by `Transform_Cq_to_Cqw`),
//!   with the stabilization term `C / h` that `ChLinkLock::IntLoadConstraint_C` clamps at
//!   the recovery speed of the system (`ChSystem::SetMaxPenetrationRecoverySpeed`, 0.6 m/s
//!   by default);
//! * the force of `ChLinkTSDA` with a linear spring and damper
//!   (`F = −k (l − l0) − c l̇` along the line from point 2 to point 1, `ChLinkTSDA::ComputeQ`),
//!   evaluated at the start of the step as the non-stiff link does.
//!
//! A body index of `None` is the fixed ground `ChBody` (origin, identity rotation). The
//! markers and the rest length come from the poses of the bodies when the links are set
//! (`ChLinkMarkers::Initialize` with absolute frames, `ChLinkTSDA::Initialize` with
//! absolute points). Units: m, s, N, N/m, N·s/m.
use super::floating::FloatingBody;
use crate::math::{Frame, Quat, Vec3};
use crate::rotation::raw_quat_matrix;

type M3 = [[f64; 3]; 3];
type M34 = [[f64; 4]; 3];
type M4 = [[f64; 4]; 4];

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
}

impl LockKind {
    /// `ChLinkLock::BuildLinkType`: active X, Y, Z, E0, E1, E2, E3.
    fn mask(self) -> [bool; 7] {
        match self {
            Self::Lock => [true, true, true, false, true, true, true],
            Self::Revolute => [true, true, true, false, true, true, false],
            Self::Prismatic => [true, true, false, false, true, true, true],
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
    Lock {
        mask: [bool; 7],
        bodies: [Option<usize>; 2],
        positions: [Vec3; 2],
        rotations: [Quat; 2],
    },
    Spring {
        bodies: [Option<usize>; 2],
        points: [Vec3; 2],
        rest: f64,
        stiffness: f64,
        damping: f64,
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

fn mv(m: &M3, v: Vec3) -> Vec3 {
    Vec3::new(
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    )
}

fn tr(m: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}

fn mm(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j])
    })
}

fn mm34(a: &M3, b: &M34) -> M34 {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j])
    })
}

fn mm4(a: &M4, b: &M4) -> M4 {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j]
        })
    })
}

/// `ChStarMatrix33`: the cross-product matrix of `v`.
fn star(v: Vec3) -> M3 {
    [[0., -v.z, v.y], [v.z, 0., -v.x], [-v.y, v.x, 0.]]
}

/// `ChGlMatrix34`: `w_local = Gl q̇`.
fn gl(q: Quat) -> M34 {
    let (e0, e1, e2, e3) = (2. * q.w, 2. * q.x, 2. * q.y, 2. * q.z);
    [[-e1, e0, e3, -e2], [-e2, -e3, e0, e1], [-e3, e2, -e1, e0]]
}

/// `ChStarMatrix44`: `q ⊗ p = star44(q) p`.
fn star44(q: Quat) -> M4 {
    let Quat { w, x, y, z } = q;
    [[w, -x, -y, -z], [x, w, -z, y], [y, z, w, -x], [z, -y, x, w]]
}

/// `ChStarMatrix44::semiTranspose`.
fn semi_transpose(mut m: M4) -> M4 {
    for (r, c) in [(1, 2), (1, 3), (2, 1), (2, 3), (3, 1), (3, 2)] {
        m[r][c] = -m[r][c];
    }
    m
}

/// `ChStarMatrix44::semiNegate`.
fn semi_negate(mut m: M4) -> M4 {
    for row in &mut m {
        for v in &mut row[1..] {
            *v = -*v;
        }
    }
    m
}

/// `Transform_Cq_to_Cqw` for one row of four quaternion derivatives.
fn to_w(cq: &[f64; 4], g: &M34) -> [f64; 3] {
    std::array::from_fn(|r| {
        let mut sum = 0.;
        for (c, v) in cq.iter().enumerate() {
            sum += v * g[r][c];
        }
        sum * 0.25
    })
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
) -> Result<Vec<Compiled>, String> {
    if links.len() > MAX_LINKS {
        return Err(format!("{} links, at most {MAX_LINKS}", links.len()));
    }
    let local = |index: Option<usize>, point: Vec3| {
        let b = pose(bodies, index);
        mv(&tr(&raw_quat_matrix(b.q)), point - b.p)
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
                    rest,
                    stiffness,
                    damping,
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
) -> (Vec<Vec<f64>>, Vec<f64>) {
    let n6 = 6 * bodies.len();
    let (mut cq, mut rhs) = (Vec::new(), Vec::new());
    for link in links {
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
        let (r1, r2, rm2) = (
            raw_quat_matrix(b1.q),
            raw_quat_matrix(b2.q),
            raw_quat_matrix(*qm2),
        );
        let pqw = (b1.p + mv(&r1, *p1)) - (b2.p + mv(&r2, *p2));
        let (gl1, gl2) = (gl(b1.q), gl(b2.q));
        let cqxt = mm(&tr(&rm2), &tr(&r2));
        let neg: M3 = std::array::from_fn(|i| std::array::from_fn(|j| -cqxt[i][j]));
        let rot1 = mm34(&mm(&mm(&neg, &r1), &star(*p1)), &gl1);
        let rot2a = mm34(&mm(&mm(&cqxt, &r2), &star(*p2)), &gl2);
        let rot2b = mm34(&mm(&tr(&rm2), &star(mv(&tr(&r2), pqw))), &gl2);
        let q1r = mm4(
            &star44(qm2.conjugate() * b2.q.conjugate()),
            &semi_transpose(star44(*qm1)),
        );
        let q2r = mm4(
            &star44(qm2.conjugate()),
            &semi_negate(semi_transpose(star44(b1.q * *qm1))),
        );
        let rel_pos = mv(&tr(&rm2), mv(&tr(&r2), pqw));
        let rel_rot = qm2.conjugate() * (b2.q.conjugate() * (b1.q * *qm1));
        let c = [
            rel_pos.x, rel_pos.y, rel_pos.z, rel_rot.w, rel_rot.x, rel_rot.y, rel_rot.z,
        ];
        for (k, _) in mask.iter().enumerate().filter(|(_, &on)| on) {
            let mut row = vec![0.; n6];
            // Rows 0-2: translation block and quaternion block; rows 3-6: quaternion block only.
            let (t1, w1, t2, w2) = if k < 3 {
                let rot2: [f64; 4] = std::array::from_fn(|j| rot2a[k][j] + rot2b[k][j]);
                (cqxt[k], to_w(&rot1[k], &gl1), neg[k], to_w(&rot2, &gl2))
            } else {
                (
                    [0.; 3],
                    to_w(&q1r[k - 3], &gl1),
                    [0.; 3],
                    to_w(&q2r[k - 3], &gl2),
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
    (cq, rhs)
}

/// Adds the forces of the springs at the states of `bodies` to `f` (`6 N`: force, then
/// torque in body axes, per body).
pub(super) fn spring_forces(links: &[Compiled], bodies: &[FloatingBody], f: &mut [f64]) {
    for link in links {
        let Compiled::Spring {
            bodies: [i1, i2],
            points: [l1, l2],
            rest,
            stiffness,
            damping,
        } = link
        else {
            continue;
        };
        let (b1, b2) = (pose(bodies, *i1), pose(bodies, *i2));
        let (r1, r2) = (raw_quat_matrix(b1.q), raw_quat_matrix(b2.q));
        let (a1, a2) = (b1.p + mv(&r1, *l1), b2.p + mv(&r2, *l2));
        let (s1, s2) = (point_speed(b1, *l1), point_speed(b2, *l2));
        let d = a1 - a2;
        let l = length(d);
        let dir = d * (1. / l);
        let force = -stiffness * (l - rest) - damping * dir.dot(s1 - s2);
        let cf = dir * force;
        for (index, b, r, a, sign) in [(*i1, b1, r1, a1, 1.), (*i2, b2, r2, a2, -1.)] {
            if let Some(i) = index {
                let applied = cf * sign;
                let torque = mv(&tr(&r), (a - b.p).cross(applied));
                for (slot, v) in f[6 * i..6 * i + 6].iter_mut().zip([
                    applied.x, applied.y, applied.z, torque.x, torque.y, torque.z,
                ]) {
                    *slot += v;
                }
            }
        }
    }
}
