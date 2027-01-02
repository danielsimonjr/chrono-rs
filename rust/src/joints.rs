//! Rigid constraints following ChLinkDistance, ChLinkRevolute and ChLinkLock.
//! Velocities combine world translations with body-local angular components,
//! keeping the principal inertia block diagonal even for rotated bodies.
use crate::{
    math::{Frame, Quat, Vec3, Wrench},
    physics::{
        ApgdSolveStats, Body, ContactLoad, ContactSolveStats, Hit, JacobiSolveStats, Laps, Nsc,
        Phase, SolveStats, StepFailure,
    },
    solver::{Bb, Constraint, Psor},
};

/// Target residual for the joint-only velocity solve.
pub(crate) const VELOCITY_TOLERANCE: f64 = 1e-10;
/// Iterations of the projected solve that continues after the active-set
/// correction fails on a set of joint rows without contacts.
const REDUNDANT_BB_ITERATIONS: usize = 4096;
/// Largest violation in m/s or rad/s that the continued solve accepts. On
/// the redundant loops of the Curiosity rover it stalls at 1.004e-10, just
/// above [VELOCITY_TOLERANCE]; contradictory rows stay at their
/// contradiction, 5e-7 and more in the tests of `step_failure.rs`.
const REDUNDANT_TOLERANCE: f64 = 1e-9;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mode {
    Rod,
    MaxDistance,
    MinDistance,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Joint {
    Distance {
        a: usize,
        b: usize,
        length: f64,
        mode: Mode,
    },
    /// Fixed length or one-sided distance limit between body-local anchors.
    DistanceAt {
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        length: f64,
        mode: Mode,
    },
    /// Coincident local anchor points with optional angular restrictions.
    Anchored {
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        rotation: Rotation,
    },
    /// ChLinkLockPrismatic. The guide is fixed to A, and B retains its
    /// initial orientation relative to A.
    Prismatic {
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        axis_a: Vec3,
        relative: Quat,
    },
    /// A prismatic guide with one or two unilateral Z stops. Signed travel
    /// is measured from the assembled markers along A's positive slide axis.
    /// Use [crate::physics::System::set_prismatic_limits] to set or remove stops.
    LimitedPrismatic {
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        axis_a: Vec3,
        relative: Quat,
        min: Option<f64>,
        max: Option<f64>,
    },
    /// ChLinkLockScrew. One positive turn of B about A's axis advances
    /// the anchor on B by the signed lead in metres.
    Screw {
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        axis_a: Vec3,
        relative: Quat,
        lead: f64,
    },
    /// The anchor on B follows a line or plane on A. An optional axis
    /// on B stays parallel to A's axis for cylindrical and planar pairs.
    Slide {
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        axis_a: Vec3,
        axis_b: Option<Vec3>,
        plane: bool,
        /// Moving marker orientation in B's axes for joint output. Older records omit it.
        marker_b: Option<Quat>,
    },
    /// A point on B slides along A's guide and B can rotate only about
    /// the perpendicular hinge axis. All stored axes are body-local.
    RevolutePrismatic {
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        slide_a: Vec3,
        hinge_a: Vec3,
        hinge_b: Vec3,
        /// Marker orientation in B, including its twist around the hinge. Absent in legacy records.
        marker_b: Option<Quat>,
    },
    /// Rigid massless arm between a revolute pivot on A and a ball on B.
    RevoluteSpherical {
        a: usize,
        b: usize,
        local_a: Vec3,
        local_b: Vec3,
        axis_a: Vec3,
        length: f64,
    },
    /// ChLinkRevoluteTranslational. A revolute pivot `p1` with axis `z1` on A
    /// is joined to a point `p2` on B that keeps `distance` along the
    /// direction `x2` and stays in the plane of `x2` and `y2`. All
    /// vectors are body-local and the directions are unit vectors.
    RevoluteTranslational {
        a: usize,
        b: usize,
        p1: Vec3,
        z1: Vec3,
        p2: Vec3,
        x2: Vec3,
        y2: Vec3,
        distance: f64,
    },
    /// A ChLinkLock subclass that re-places marker 2 at every update
    /// (ChLinkLockLinActuator). See [MarkerLink].
    Marker(MarkerLink),
    /// ChLinkMotionImposed: six rows holding frame 1 on a moving frame of
    /// body B. See [MotionImposedLink].
    MotionImposed(MotionImposedLink),
    /// ChLinkMotorRotationSpeed with angle drift avoidance: three mate rows and three rotation rows on a frame
    /// that turns with the integrated speed. See [RotationSpeedLink].
    RotationSpeed(RotationSpeedLink),
    Drive(crate::drive::Drive),
    /// Constrain the center to a fixed line, leaving rotation free.
    Guide {
        body: usize,
        origin: Vec3,
        axis: Vec3,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Rotation {
    Free,
    /// Unit hinge axes in the respective body frames.
    Hinge {
        axis_a: Vec3,
        axis_b: Vec3,
    },
    /// ChLinkLockRevolute marker orientations in each body's local axes.
    /// Relative rotation is free about marker Z.
    LockRevolute {
        marker_a: Quat,
        marker_b: Quat,
    },
    /// Perpendicular bearing axes in the respective body frames.
    Universal {
        axis_a: Vec3,
        axis_b: Vec3,
    },
    /// ChLinkUniversal on a frame whose quaternion is not normalized: its orientation in each body's local axes, near
    /// unit length. See [Joint::universal_compiled].
    UniversalMarkers {
        marker_a: Quat,
        marker_b: Quat,
    },
    /// Initial orientation of B relative to A. The point rows and the
    /// rotation-vector error are expressed in world axes. [Joint::weld]
    /// stored this before it took [Self::LockFixed]; checkpoints with
    /// anchored subtag 2 and the rows of [Joint::Prismatic] keep it.
    Locked(Quat),
    /// ChLinkLockLock and ChLinkMateFix: marker orientations in each body's
    /// local axes. The point rows are expressed in marker B axes and the
    /// angular rows are the vector part of the quaternion of marker A in
    /// marker B; on a turning B the point rows gain -omega_B x C.
    LockFixed {
        marker_a: Quat,
        marker_b: Quat,
    },
    /// ChLinkLockSpherical and ChLinkMateSpherical. The point rows use marker B.
    /// Each reaction is reported in its own marker axes. Rotation is free.
    LockSpherical {
        marker_a: Quat,
        marker_b: Quat,
    },
}

impl Rotation {
    /// The joint keeps the multipliers of its rows after a step: the lock joints with marker orientations.
    fn reports_multipliers(self) -> bool {
        matches!(
            self,
            Self::LockFixed { .. } | Self::LockSpherical { .. } | Self::LockRevolute { .. }
        )
    }
}

fn pair(a: usize, b: usize, bodies: &[Body]) -> Option<(&Body, &Body)> {
    let (first, second) = (bodies.get(a)?, bodies.get(b)?);
    if a == b
        || (first.fixed && second.fixed)
        || first.is_removed()
        || second.is_removed()
        || [first, second].iter().any(|body| {
            !body.position.is_finite()
                || !body.orientation.is_finite()
                || body.orientation.norm() == 0.0
        })
    {
        return None;
    }
    Some((first, second))
}

/// Common representation of center and off-center distance links.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct DistanceData {
    pub bodies: [usize; 2],
    pub local: [Vec3; 2],
    pub length: f64,
    pub mode: Mode,
}

impl DistanceData {
    pub(crate) fn joint(self) -> Joint {
        let [a, b] = self.bodies;
        let [local_a, local_b] = self.local;
        Joint::DistanceAt {
            a,
            b,
            local_a,
            local_b,
            length: self.length,
            mode: self.mode,
        }
    }
}

impl Joint {
    /// The two bodies of the joint (ChLink::GetBody1 and GetBody2), in the order of its constructor: the bodies that a
    /// sleeping system wakes together. A [Joint::Guide] holds one body to the world and names it twice.
    pub fn bodies(&self) -> [usize; 2] {
        match *self {
            Self::Distance { a, b, .. }
            | Self::DistanceAt { a, b, .. }
            | Self::Anchored { a, b, .. }
            | Self::Prismatic { a, b, .. }
            | Self::LimitedPrismatic { a, b, .. }
            | Self::Screw { a, b, .. }
            | Self::Slide { a, b, .. }
            | Self::RevolutePrismatic { a, b, .. }
            | Self::RevoluteSpherical { a, b, .. }
            | Self::RevoluteTranslational { a, b, .. } => [a, b],
            Self::Marker(link) => [link.a, link.b],
            Self::MotionImposed(link) => [link.a, link.b],
            Self::RotationSpeed(link) => [link.mate.a, link.mate.b],
            Self::Drive(drive) => drive.bodies(),
            Self::Guide { body, .. } => [body, body],
        }
    }

    pub(crate) fn distance_data(self) -> Option<DistanceData> {
        let (a, b, local, length, mode) = match self {
            Self::Distance { a, b, length, mode } => (a, b, [Vec3::ZERO; 2], length, mode),
            Self::DistanceAt {
                a,
                b,
                local_a,
                local_b,
                length,
                mode,
            } => (a, b, [local_a, local_b], length, mode),
            _ => return None,
        };
        Some(DistanceData {
            bodies: [a, b],
            local,
            length,
            mode,
        })
    }

    /// Attach a rod or distance limit at two world-space points. Each
    /// attachment follows its own body. The target length is in metres.
    pub fn distance_at(
        a: usize,
        b: usize,
        point_a: Vec3,
        point_b: Vec3,
        length: f64,
        mode: Mode,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let distance = (point_a - point_b).norm();
        if !length.is_finite()
            || length <= 0.
            || !distance.is_finite()
            || (distance == 0. && mode != Mode::MaxDistance)
        {
            return None;
        }
        let local_a = first.point_to_local(point_a);
        let local_b = second.point_to_local(point_b);
        (local_a.is_finite() && local_b.is_finite()).then_some(Self::DistanceAt {
            a,
            b,
            local_a,
            local_b,
            length,
            mode,
        })
    }

    fn anchored(
        a: usize,
        b: usize,
        point: Vec3,
        bodies: &[Body],
        rotation: Rotation,
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let local_a = first.frame().inverse_transform_point(point);
        let local_b = second.frame().inverse_transform_point(point);
        (local_a.is_finite() && local_b.is_finite()).then_some(Self::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation,
        })
    }

    /// Keep a world point shared between two bodies, allowing free rotation.
    pub fn spherical(a: usize, b: usize, point: Vec3, bodies: &[Body]) -> Option<Self> {
        Self::anchored(a, b, point, bodies, Rotation::Free)
    }

    /// Allow relative rotation about a world axis through the specified point.
    pub fn revolute(a: usize, b: usize, point: Vec3, axis: Vec3, bodies: &[Body]) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        if !axis.is_finite() || axis.norm() < f64::MIN_POSITIVE {
            return None;
        }
        let axis = axis.normalized();
        let rotation = Rotation::Hinge {
            axis_a: first.frame().rotation.conjugate().rotate(axis),
            axis_b: second.frame().rotation.conjugate().rotate(axis),
        };
        Self::anchored(a, b, point, bodies, rotation)
    }

    /// ChLinkLockRevolute. Both markers start at the same world pose.
    /// The hinge turns about frame Z. Translation rows follow marker B,
    /// so swapping bodies changes the correction for a displaced pivot.
    pub fn lock_revolute(a: usize, b: usize, frame: Frame, bodies: &[Body]) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        if !frame.rotation.norm().is_normal() {
            return None;
        }
        let q = frame.rotation.normalized();
        if first.assigned_basis().is_some() || second.assigned_basis().is_some() {
            let anchor = |body: &Body| match body.assigned_basis() {
                Some(basis) => basis.transpose() * (frame.position - body.position),
                None => body.frame().inverse_transform_point(frame.position),
            };
            let (local_a, local_b) = (anchor(first), anchor(second));
            return (local_a.is_finite() && local_b.is_finite()).then_some(Self::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::LockRevolute {
                    marker_a: first.orientation.conjugate() * q,
                    marker_b: second.orientation.conjugate() * q,
                },
            });
        }
        let rotation = Rotation::LockRevolute {
            marker_a: (first.frame().rotation.conjugate() * q).normalized(),
            marker_b: (second.frame().rotation.conjugate() * q).normalized(),
        };
        Self::anchored(a, b, frame.position, bodies, rotation)
    }

    /// Permit sliding along an axis through a world-space point. The axis
    /// follows A and the initial relative orientation remains locked.
    pub fn prismatic(a: usize, b: usize, point: Vec3, axis: Vec3, bodies: &[Body]) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        if !axis.is_finite() || axis.norm() < f64::MIN_POSITIVE {
            return None;
        }
        let (fa, fb) = (first.frame(), second.frame());
        let local_a = fa.inverse_transform_point(point);
        let local_b = fb.inverse_transform_point(point);
        (local_a.is_finite() && local_b.is_finite()).then_some(Self::Prismatic {
            a,
            b,
            local_a,
            local_b,
            axis_a: fa.rotation.conjugate().rotate(axis.normalized()),
            relative: fa.rotation.conjugate() * fb.rotation,
        })
    }

    /// Preserve the initial relative pose, constraining all six relative DOFs.
    pub fn weld(a: usize, b: usize, bodies: &[Body]) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        // Prefer the moving body's center when welding to ground, eliminating
        // coupling between angular and linear constraint rows.
        let point = if first.fixed {
            second.position
        } else if second.fixed {
            first.position
        } else {
            first.position * 0.5 + second.position * 0.5
        };
        Self::weld_at(a, b, point, bodies)
    }

    /// ChLinkLockLock (ChLinkMateFix) at a world point: [Self::weld] with the
    /// constraint anchored at `point` instead of the bodies' midpoint. Both
    /// markers start with world axes, as `Initialize(body1, body2,
    /// ChFrame(point))` sets them; the residual is measured in marker B axes,
    /// so on a turning B its rate gains -omega_B x C, as in the C++ rows.
    pub fn weld_at(a: usize, b: usize, point: Vec3, bodies: &[Body]) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let rotation = Rotation::LockFixed {
            marker_a: first.frame().rotation.normalized().conjugate(),
            marker_b: second.frame().rotation.normalized().conjugate(),
        };
        Self::anchored(a, b, point, bodies, rotation)
    }

    /// ChLinkLockSpherical (ChLinkMateSpherical) at a world point with a
    /// marker of world axes: unlike [Self::spherical], whose rows use world
    /// axes, the separation is measured in marker B axes, so on a turning B
    /// its rate gains -omega_B x C.
    pub fn lock_spherical(a: usize, b: usize, point: Vec3, bodies: &[Body]) -> Option<Self> {
        Self::lock_spherical_frame(a, b, Frame::new(point, Quat::IDENTITY), bodies)
    }

    /// ChLinkLockSpherical initialized on a world frame, `Initialize(body1, body2, frame)`: the separation is
    /// measured in the axes of the frame as marker B carries them. With world axes this is [Self::lock_spherical].
    pub fn lock_spherical_frame(a: usize, b: usize, frame: Frame, bodies: &[Body]) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        if !frame.rotation.norm().is_normal() {
            return None;
        }
        let marker_a = (first.frame().rotation.normalized().conjugate()
            * frame.rotation.normalized())
        .normalized();
        let marker_b = (second.frame().rotation.normalized().conjugate()
            * frame.rotation.normalized())
        .normalized();
        Self::anchored(
            a,
            b,
            frame.position,
            bodies,
            Rotation::LockSpherical { marker_a, marker_b },
        )
    }
}

/// Algorithm for projecting the trial rigid-body velocities.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Solver {
    #[default]
    Psor,
    BarzilaiBorwein,
    /// Also solve non-smooth contacts with Chrono's coupled cone projection.
    BarzilaiBorweinContact,
    /// Simultaneous sweeps for scalar and NSC contact rows using the world’s Jacobi settings.
    PJacobi,
    /// Sequential ChSolverPSOR updates for joint and NSC contact rows.
    ChronoPsor,
    /// Sequential accelerated projected gradient descent for joint and NSC rows.
    Apgd,
    /// ChSolverBB with its defaults (diagonal preconditioning, tolerance zero) for
    /// joint and NSC contact rows of every step, with or without contacts, as Chrono
    /// Vehicle sets it up: the iteration count of
    /// [crate::physics::BbContactSettings], the best iterate at exhaustion, sliding
    /// friction only.
    ChronoBb,
    /// GMRES, BiCGSTAB or MINRES on the bilateral rigid Schur complement.
    /// Requires linearized implicit Euler, no shaft or stiffness blocks, and
    /// no unilateral, boxed or nonsmooth contact rows.
    Krylov(crate::linear::IterativeLsMethod),
}

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct SolverSettings {
    pub recovery_speed: Option<f64>,
    /// Simulation time at the start of the step, in seconds. Set by the system.
    pub time: f64,
    /// Solve [Solver::ChronoBb] without the diagonal preconditioner of ChSolverBB.
    pub bb_unscaled: bool,
    /// Gather the last accepted step's joint multipliers for the YAML solver.
    pub warm_start_joints: bool,
    /// Assemble the marker Jacobians with the Cq-to-Cqw mapping of ChLinkLock.
    pub full_marker_rows: bool,
    pub bb_contact: crate::physics::BbContactSettings,
    pub jacobi: crate::solver::PJacobi,
    pub chrono_psor: crate::solver::ChronoPsor,
    pub apgd: crate::solver::Apgd,
    pub archived_apgd: bool,
    /// [crate::physics::CompiledQuirks::revolute_spherical_jacobian].
    pub compiled_revolute_spherical: bool,
    /// Stop when the rows of the joints are built, for [rows]. The value tells whether the system has no recovery speed.
    pub rows_only: Option<bool>,
}

impl Solver {
    pub(crate) fn coupled_contacts(self) -> bool {
        matches!(
            self,
            Self::BarzilaiBorweinContact
                | Self::PJacobi
                | Self::ChronoPsor
                | Self::Apgd
                | Self::ChronoBb
        )
    }
}

fn components(base: usize, n: Vec3) -> [(usize, f64); 3] {
    [(base, n.x), (base + 1, n.y), (base + 2, n.z)]
}

fn row(id: usize, n: Vec3) -> Vec<(usize, f64)> {
    components(6 * id, n).to_vec()
}

fn perpendiculars(axis: Vec3) -> [Vec3; 2] {
    let u = axis
        .cross(if axis.x.abs() < 0.8 { Vec3::X } else { Vec3::Y })
        .normalized();
    [u, axis.cross(u)]
}

// In marker B axes, delta_dot = (0, omega_A - omega_B) * delta / 2.
// Project on one axis for a solver row or on the weighted sum for output.
fn lock_rotation_gradient(delta: Quat, axis: Vec3) -> Vec3 {
    0.5 * (delta.w * axis + delta.vector().cross(axis))
}

// Reaction on marker 2 is expressed in its axes. Translation rows act
// at marker 1, so only marker 2 needs a lever arm for the force.
fn lock_marker_reactions(delta: Quat, offset: Vec3, force: Vec3, angular: Vec3) -> [Wrench; 2] {
    let moment = lock_rotation_gradient(delta, angular);
    [
        Wrench {
            force: delta.conjugate().rotate(-force),
            torque: delta.conjugate().rotate(moment),
        },
        Wrench {
            force,
            torque: offset.cross(force) - moment,
        },
    ]
}

/// ChLinkLock rotation rows: the listed vector components of the quaternion
/// of marker A in marker B axes, which is the identity when the markers agree.
fn lock_rows(
    markers: [Quat; 2],
    axes: &[Vec3],
    indices: [usize; 2],
    orientations: [Quat; 2],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) {
    let ([a, b], [qa, qb], [marker_a, marker_b]) = (indices, orientations, markers);
    let basis = qb * marker_b;
    let delta = basis.conjugate() * (qa * marker_a);
    for &axis in axes {
        let gradient = lock_rotation_gradient(delta, axis);
        let n = basis.rotate(gradient);
        let mut jac = components(6 * a + 3, qa.conjugate().rotate(n)).to_vec();
        jac.extend(components(6 * b + 3, qb.conjugate().rotate(-n)));
        constraints.push(Constraint::bilateral(jac, delta.vector().dot(axis) / dt));
    }
}

// For nearly aligned hinge axes, atan2(y, x) can round differently from
// y / x even at angles below sqrt(epsilon). A one-bit difference in this
// constraint changes the BB iterate during braking. Use the same corrected
// atan2 as tire camber in this small-angle range on native hosts.
// WebAssembly retains its compiled replay convention.
fn hinge_angle(sine: f64, cosine: f64, correct_small_angles: bool) -> f64 {
    if correct_small_angles && cosine > 0. && sine <= f64::EPSILON.sqrt() * cosine {
        crate::math::camber_atan2(sine, cosine)
    } else {
        sine.atan2(cosine)
    }
}

fn angular_rows(
    rotation: Rotation,
    indices: [usize; 2],
    orientations: [Quat; 2],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    let [a, b] = indices;
    let [qa, qb] = orientations;
    let mut add = |n: Vec3, error: Vec3| {
        let mut jac = components(6 * a + 3, qa.conjugate().rotate(-n)).to_vec();
        jac.extend(components(6 * b + 3, qb.conjugate().rotate(n)));
        constraints.push(Constraint::bilateral(jac, error.dot(n) / dt));
    };
    match rotation {
        Rotation::Free | Rotation::LockSpherical { .. } => (),
        Rotation::LockFixed { marker_a, marker_b } => {
            lock_rows(
                [marker_a, marker_b],
                &[Vec3::X, Vec3::Y, Vec3::Z],
                indices,
                orientations,
                dt,
                constraints,
            );
        }
        Rotation::Universal { axis_a, axis_b } => {
            universal::append([axis_a, axis_b], indices, orientations, dt, constraints)?;
        }
        Rotation::UniversalMarkers { marker_a, marker_b } => {
            let markers = [marker_a, marker_b];
            universal_markers::append(markers, indices, orientations, dt, constraints)?;
        }
        Rotation::Hinge { axis_a, axis_b } => {
            if !axis_a.is_finite()
                || !axis_b.is_finite()
                || axis_a.norm() == 0.
                || axis_b.norm() == 0.
            {
                return Err(());
            }
            let x = qa.rotate(axis_a.normalized());
            let y = qb.rotate(axis_b.normalized());
            let basis = perpendiculars(x);
            let cross = x.cross(y);
            let dot = x.dot(y);
            let sine = cross.norm();
            let error = if sine > 0.0 {
                cross.normalized() * hinge_angle(sine, dot, cfg!(not(target_arch = "wasm32")))
            } else if dot < 0.0 {
                basis[0] * std::f64::consts::PI
            } else {
                Vec3::ZERO
            };
            for n in basis {
                add(n, error);
            }
        }
        Rotation::LockRevolute { marker_a, marker_b } => {
            lock_rows(
                [marker_a, marker_b],
                &[Vec3::X, Vec3::Y],
                indices,
                orientations,
                dt,
                constraints,
            );
        }
        Rotation::Locked(relative) => {
            if !relative.is_finite() || relative.norm() == 0. {
                return Err(());
            }
            let delta = qb * (qa * relative.normalized()).conjugate();
            // Shortest rotation mapping the desired frame into the actual one.
            let v = if delta.w < 0.0 {
                -delta.vector()
            } else {
                delta.vector()
            };
            let error = v.normalized() * (2.0 * v.norm().atan2(delta.w.abs()));
            for n in [Vec3::X, Vec3::Y, Vec3::Z] {
                add(n, error);
            }
        }
    }
    Ok(())
}

pub(crate) struct ContactStep<'a> {
    pub material: Nsc,
    pub hits: &'a [Hit],
    pub loads: &'a mut [ContactLoad],
    pub reactions: &'a mut [ContactLoad],
    pub local_spins: &'a [Vec3],
    /// ChFeeder items: they write the `Ct` terms of the contacts of their bodies.
    pub feeders: &'a [crate::physics::Feeder],
    /// One flag per hit when there are feeders: the compiled contact has the bodies of the hit in the other order.
    pub feeder_swaps: &'a [bool],
    /// The composite material of each hit when the system has contact hooks, else none.
    pub composites: &'a [crate::physics::Composite],
}

/// World-space reaction on body A about the anchor specified by the query.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointReaction {
    /// Force in newtons.
    pub force: Vec3,
    /// Moment in newton-metres about the joint anchor at the end of the step.
    pub torque: Vec3,
}

/// World-space load on one body of a joint at the end of a step.
/// The anchor and mass center are captured with the load, so later changes
/// to a body's pose cannot change the reported moment arms.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnchorReaction {
    /// World position of this body's joint anchor in metres.
    pub anchor: Vec3,
    /// Reaction force in newtons.
    pub force: Vec3,
    /// Moment about this body's anchor in N·m.
    pub torque: Vec3,
    /// World position of this body's center of mass in metres.
    pub center: Vec3,
    /// Moment about this body's center of mass in N·m.
    pub center_torque: Vec3,
}

impl AnchorReaction {
    /// Projected Euler scatters the reaction on marker 2 before the
    /// position solve. ChLink::GetReaction1 transfers its opposite at the
    /// final pose, including the new arm between the markers.
    pub(crate) fn project_pair(
        &mut self,
        second: &mut Self,
        joint: Joint,
        bodies: &[Body],
        initial: &[Quat],
    ) -> Option<()> {
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            ..
        } = joint
        else {
            return Some(());
        };
        let (first_body, second_body) = pair(a, b, bodies)?;
        let first_point = first_body.position + first_body.frame().rotation.rotate(local_a);
        let rotation = second_body.frame().rotation;
        let second_point = second_body.position + rotation.rotate(local_b);
        let turn = rotation * initial[b].conjugate();
        let force = turn.rotate(second.force);
        let torque = turn.rotate(second.torque);
        *second = Self::new(second_point, second_body.position, force, torque).ok()?;
        *self = Self::new(
            first_point,
            first_body.position,
            -force,
            -torque + (first_point - second_point).cross(force),
        )
        .ok()?;
        Some(())
    }

    /// Projected Euler stores reaction 2 before stabilizing positions.
    /// Keep that wrench in its marker axes and shift its opposite between
    /// the final anchors, as ChLink::GetReaction1 does.
    pub(crate) fn after_projection(
        loads: [Self; 2],
        before: [&Body; 2],
        after: [&Body; 2],
    ) -> Option<[Self; 2]> {
        let anchor = |i: usize| {
            let local = before[i].frame().inverse_transform_point(loads[i].anchor);
            after[i].point_to_world(local)
        };
        let (a, b) = (anchor(0), anchor(1));
        let turn = after[1].orientation * before[1].orientation.conjugate();
        let force = turn.rotate(loads[1].force);
        let torque = turn.rotate(loads[1].torque);
        Some([
            Self::new(a, after[0].position, -force, -torque + (a - b).cross(force)).ok()?,
            Self::new(b, after[1].position, force, torque).ok()?,
        ])
    }

    fn new(anchor: Vec3, center: Vec3, force: Vec3, torque: Vec3) -> Result<Self, ()> {
        let center_torque = torque + (anchor - center).cross(force);
        if ![anchor, center, force, torque, center_torque]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(());
        }
        Ok(Self {
            anchor,
            center,
            force,
            torque,
            center_torque,
        })
    }
}

/// Keep the accepted pose with each scalar load. The anchor forces can
/// be recovered on demand without storing redundant force and moment data.
#[derive(Clone, Debug)]
pub(crate) struct DistanceSample {
    pub tension: f64,
    centers: [Vec3; 2],
    anchors: [Vec3; 2],
}

impl DistanceSample {
    pub(crate) fn new(joint: Joint, bodies: &[Body], tension: f64) -> Self {
        let DistanceData {
            bodies: [a, b],
            local: [ra, rb],
            ..
        } = joint.distance_data().expect("validated distance row");
        Self {
            tension,
            centers: [bodies[a].position, bodies[b].position],
            anchors: [bodies[a].point_to_world(ra), bodies[b].point_to_world(rb)],
        }
    }

    pub(crate) fn loads(&self) -> Option<[AnchorReaction; 2]> {
        let [a, b] = self.anchors;
        // GetReaction2 is expressed along the updated B-to-A axis.
        // Vec3::normalized follows Chrono's +X convention at zero length.
        let force_b = (a - b).normalized() * self.tension;
        Some([
            AnchorReaction::new(a, self.centers[0], -force_b, Vec3::ZERO).ok()?,
            AnchorReaction::new(b, self.centers[1], force_b, Vec3::ZERO).ok()?,
        ])
    }
}

#[derive(Default)]
pub(crate) struct Projection {
    pub drives: Vec<f64>,
    pub sliders: Vec<(usize, [AnchorReaction; 2])>,
    pub universals: Vec<(usize, [UniversalReaction; 2])>,
    pub distances: Vec<(usize, DistanceSample)>,
    pub links: Vec<(usize, [AnchorReaction; 2])>,
    pub stats: Option<SolveStats>,
    pub bb_trace: Option<crate::solver::BbContactTrace>,
    /// The part of the finite element meshes in the solution.
    pub block: Option<implicit::BlockSolution>,
    /// The multipliers of the rows of each joint, per second of the step (`StateGatherReactions`).
    pub multipliers: Vec<RowMultipliers>,
    /// The rows of each joint, for [rows].
    pub rows: Vec<Vec<Constraint>>,
}

/// [project_stiff] without stiff loads, for the contact tests.
#[cfg(test)]
pub(crate) fn project(
    solver: (Solver, SolverSettings),
    reactions: (&[Joint], &[f64]),
    shafts: Option<&mut crate::coupled::ShaftRows<'_>>,
    contacts: Option<ContactStep<'_>>,
    previous: &[Body],
    bodies: &mut [Body],
    dt: f64,
) -> Result<Projection, StepFailure> {
    project_stiff(
        solver,
        (reactions.0, reactions.1, None),
        shafts,
        contacts,
        previous,
        bodies,
        dt,
    )
}

// The mask is in the position and quaternion coordinates of ChLinkLock.
// Retain six columns per body, including the zero translation terms of
// angular rows, for the BB reduction and diagonal preconditioner.
fn append_lock_rows(
    rows: &lock::LockJacobians,
    [(a, qa), (b, qb)]: [(usize, Quat); 2],
    indices: &[usize],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) {
    let ga = crate::mbd_matrix::gl(qa);
    let gb = crate::mbd_matrix::gl(qb);
    let (p, q) = (rows.rel_pos, rows.rel_rot);
    let gap = [p.x, p.y, p.z, q.w, q.x, q.y, q.z];
    for &src in indices {
        let mut jac = Vec::with_capacity(12);
        for (body, row) in [
            (a, lock::cqw_row(&rows.cq1[src], &ga.0)),
            (b, lock::cqw_row(&rows.cq2[src], &gb.0)),
        ] {
            jac.extend(row.into_iter().enumerate().map(|(k, v)| (6 * body + k, v)));
        }
        constraints.push(Constraint::bilateral(jac, gap[src] * dt.recip()));
    }
}

/// The rows of an anchored joint (point rows, then the rows of its rotation) at the poses `poses`.
fn anchored_rows(
    joint: Joint,
    full_marker_rows: bool,
    poses: &[Body],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    let Joint::Anchored {
        a,
        b,
        local_a,
        local_b,
        rotation,
    } = joint
    else {
        return Err(());
    };
    let (first, second) = pair(a, b, poses).ok_or(())?;
    let qa = first.frame().rotation;
    let qb = second.frame().rotation;
    let ra = qa.rotate(local_a);
    let rb = qb.rotate(local_b);
    let error = (first.position - second.position) + (ra - rb);
    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    // ChLinkLock and ChLinkMateGeneric express the separation in
    // the rotating marker B axes; differentiating it adds
    // -omega_B x error to the relative point velocity.
    let marker_b = match rotation {
        Rotation::LockRevolute { marker_a, marker_b }
        | Rotation::LockSpherical { marker_a, marker_b }
        | Rotation::LockFixed { marker_a, marker_b } => {
            if ![marker_a, marker_b]
                .iter()
                .all(|q| (q.norm() - 1.).abs() <= 1e-10)
            {
                return Err(());
            }
            Some(marker_b)
        }
        _ => None,
    };
    if full_marker_rows {
        if let Rotation::UniversalMarkers { marker_a, marker_b } = rotation {
            use crate::mbd_matrix::{eigen_mul, star33, Matrix33};
            let m = |q| Matrix33::from_raw_quaternion(q).ok_or(());
            let (qa, qb) = (first.orientation, second.orientation);
            let (ub, va) = (
                m(lock::cross_q(qa, marker_a))? * Vec3::X,
                m(lock::cross_q(qb, marker_b))? * Vec3::Y,
            );
            let pa = eigen_mul(m(qa)?, star33(local_a)).0;
            let pb = eigen_mul(m(qb)?, star33(local_b)).0;
            let d = (second.position + m(qb)? * local_b) - (first.position + m(qa)? * local_a);
            for (k, n) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                let mut jac = row(a, -n);
                jac.extend(
                    pa[k]
                        .into_iter()
                        .enumerate()
                        .map(|(i, x)| (6 * a + 3 + i, x)),
                );
                jac.extend(row(b, n));
                jac.extend(
                    pb[k]
                        .into_iter()
                        .enumerate()
                        .map(|(i, x)| (6 * b + 3 + i, -x)),
                );
                constraints.push(Constraint::bilateral(jac, n.dot(d) * dt.recip()));
            }
            let sa = eigen_mul(m(qa)?, star33(m(marker_a)? * Vec3::X));
            let sb = eigen_mul(m(qb)?, star33(m(marker_b)? * Vec3::Y));
            let mut jac = row(a, Vec3::ZERO);
            jac.extend(components(6 * a + 3, -(sa.transpose() * va)));
            jac.extend(row(b, Vec3::ZERO));
            jac.extend(components(6 * b + 3, -(sb.transpose() * ub)));
            constraints.push(Constraint::bilateral(jac, ub.dot(va) * dt.recip()));
            return Ok(());
        }
        if let Rotation::LockRevolute { marker_a, marker_b }
        | Rotation::LockSpherical { marker_a, marker_b } = rotation
        {
            // The algebraically equivalent compact derivative below rounds
            // differently. Keep the original order of the two marker transforms
            // and the quaternion derivative projection in the coupled BB solve.
            let (qa, qb) = (first.orientation, second.orientation);
            let rows = lock::lock_with_basis(
                [(local_a, marker_a), (local_b, marker_b)],
                (first.position, qa),
                (second.position, qb),
                None,
                [first.assigned_basis(), second.assigned_basis()],
            );
            let indices: &[usize] = if matches!(rotation, Rotation::LockRevolute { .. }) {
                &[0, 1, 2, 4, 5]
            } else {
                &[0, 1, 2]
            };
            append_lock_rows(&rows, [(a, qa), (b, qb)], indices, dt, constraints);
            return Ok(());
        }
    }
    let (axes, arm_b) = if let Some(marker_b) = marker_b {
        let basis = qb * marker_b;
        (axes.map(|n| basis.rotate(n)), rb + error)
    } else {
        (axes, rb)
    };
    for n in axes {
        let mut jac = row(a, n);
        jac.extend(components(6 * a + 3, qa.conjugate().rotate(ra.cross(n))));
        jac.extend(row(b, -n));
        jac.extend(components(
            6 * b + 3,
            qb.conjugate().rotate(arm_b.cross(-n)),
        ));
        constraints.push(Constraint::bilateral(jac, error.dot(n) / dt));
    }
    angular_rows(rotation, [a, b], [qa, qb], dt, constraints)?;
    Ok(())
}

/// One iteration of `DoAssembly(POSITION)`: the velocities of `bodies`, zero at entry, become the displacements over one
/// second that close every joint and motor from the poses of `previous`, the least ones weighted by mass, and the poses
/// move by them.
pub(crate) fn project_positions(
    joints: &[Joint],
    previous: &[Body],
    bodies: &mut [Body],
) -> Result<(), StepFailure> {
    let settings = SolverSettings {
        recovery_speed: Some(1e3),
        ..SolverSettings::default()
    };
    let solver = (Solver::BarzilaiBorwein, settings);
    project_stiff(
        solver,
        (joints, &[], None),
        None,
        None,
        previous,
        bodies,
        1.,
    )
    .map(|_| ())
}

// Solve J*v + C(q)/dt = 0 (or >= 0 for limits), then correct the trial drift. The linearised implicit terms of stiff loads, when
// given, are part of the system matrix of the step.
pub(crate) fn project_stiff(
    solver: (Solver, SolverSettings),
    links: (&[Joint], &[f64], Option<&implicit::Stiffness>),
    shafts: Option<&mut crate::coupled::ShaftRows<'_>>,
    contacts: Option<ContactStep<'_>>,
    previous: &[Body],
    bodies: &mut [Body],
    dt: f64,
) -> Result<Projection, StepFailure> {
    let laps = &mut Laps::off();
    let fresh = contacts.as_ref().is_some_and(|c| !c.hits.is_empty());
    crate::timer::run_now(async {
        Some(
            project_phases(
                solver, links, None, shafts, contacts, fresh, previous, bodies, dt, laps, None,
            )
            .await,
        )
    })
    // Without a clock no reading waits.
    .unwrap_or(Err(StepFailure::NotFinite))
}

/// [project_stiff] with the timers of the step.
#[allow(clippy::too_many_arguments)]
pub(crate) async fn project_phases(
    (solver, mut settings): (Solver, SolverSettings),
    (joints, previous_reactions, stiffness): (&[Joint], &[f64], Option<&implicit::Stiffness>),
    history: Option<(&[RowMultipliers], &[usize])>,
    mut shafts: Option<&mut crate::coupled::ShaftRows<'_>>,
    contacts: Option<ContactStep<'_>>,
    // Includes the first free step after NSC contact, even though that
    // projection must have no contact rows or contact solver.
    fresh: bool,
    previous: &[Body],
    bodies: &mut [Body],
    dt: f64,
    laps: &mut Laps,
    scaled: Option<&[f64]>,
) -> Result<Projection, StepFailure> {
    let mut result = Projection {
        drives: vec![0.; joints.len()],
        ..Projection::default()
    };
    if joints.is_empty() && contacts.is_none() && shafts.is_none() && stiffness.is_none() {
        return Ok(result);
    }
    let mut inv = Vec::with_capacity(6 * bodies.len());
    let coupled = contacts.is_some() && solver.coupled_contacts();
    let mut free = Vec::with_capacity(6 * bodies.len());
    let initial = |id: usize| previous.get(id).map(|body| body.position);
    for (id, (body, old)) in bodies.iter().zip(previous).enumerate() {
        if body.fixed {
            free.extend([0.; 6]);
            inv.extend([0.; 6]);
        } else {
            let v = body.velocity;
            let w = if coupled {
                contacts
                    .as_ref()
                    .and_then(|c| c.local_spins.get(id))
                    .copied()
                    .unwrap_or_else(|| contact::local_spin(old, body.angular_velocity))
            } else {
                old.frame()
                    .rotation
                    .conjugate()
                    .rotate(body.angular_velocity)
            };
            free.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
            inv.extend([1.0 / body.mass(); 3]);
            let i = body.inertia;
            if settings.full_marker_rows && (i.x * (i.y * i.z)).is_normal() {
                let scale = (i.x * (i.y * i.z)).recip();
                inv.extend([i.y * i.z * scale, i.z * i.x * scale, i.x * i.y * scale]);
            } else {
                inv.extend([1.0 / i.x, 1.0 / i.y, 1.0 / i.z]);
            }
        }
    }
    if let Some(p) = scaled {
        for ((f, m), v) in free.iter_mut().zip(&inv).zip(p) {
            *f = *m * *v;
        }
    }
    let mut constraints = Vec::new();
    let mut drives = Vec::new();
    let mut sliders = Vec::new();
    let mut universals = Vec::new();
    let mut distances = Vec::new();
    let mut links = Vec::new();
    let mut starts = Vec::with_capacity(joints.len());
    // ChLink rows clamp C/dt at the system recovery speed, 0.6 by default.
    let link_speed = settings.recovery_speed.unwrap_or(0.6);
    for (index, &joint) in joints.iter().enumerate() {
        let start = constraints.len();
        starts.push(start);
        let fail = StepFailure::Joint(index);
        match joint {
            Joint::Distance { a, b, length, mode }
            | Joint::DistanceAt {
                a, b, length, mode, ..
            } => {
                let mut delta = initial(a).ok_or(fail)? - initial(b).ok_or(fail)?;
                let anchors = if let Joint::DistanceAt {
                    local_a, local_b, ..
                } = joint
                {
                    let (first, second) = pair(a, b, previous).ok_or(fail)?;
                    delta += first.direction_to_world(local_a) - second.direction_to_world(local_b);
                    Some((local_a, local_b))
                } else {
                    None
                };
                let d = delta.norm();
                if a == b || !length.is_finite() || length <= 0.0 || !d.is_finite() {
                    return Err(fail);
                }
                let sign = if mode == Mode::MaxDistance { -1.0 } else { 1.0 };
                let n = if d == 0.0 {
                    if mode != Mode::MaxDistance {
                        return Err(fail);
                    }
                    let mut trial = bodies[a].position - bodies[b].position;
                    if let Some((ra, rb)) = anchors {
                        trial +=
                            bodies[a].direction_to_world(ra) - bodies[b].direction_to_world(rb);
                    }
                    if trial.norm() <= length {
                        distances.push((index, None));
                        continue;
                    }
                    trial.normalized() * sign
                } else {
                    delta * (sign / d)
                };
                let mut jac = row(a, n);
                jac.extend(row(b, -n));
                if let Some((ra, rb)) = anchors {
                    // n · (ω × r) = ω · (r × n), with ω and r in the
                    // principal frame and opposite forces at the two ends.
                    let ja = ra.cross(previous[a].direction_to_local(n));
                    let jb = rb.cross(previous[b].direction_to_local(-n));
                    jac.extend(components(6 * a + 3, ja));
                    jac.extend(components(6 * b + 3, jb));
                }
                distances.push((index, Some((constraints.len(), sign))));
                let bias = sign * (d - length) / dt;
                constraints.push(if mode == Mode::Rod {
                    Constraint::bilateral(jac, bias)
                } else {
                    Constraint::unilateral(jac, bias)
                });
            }
            Joint::Anchored { rotation, .. } => {
                if matches!(
                    rotation,
                    Rotation::Universal { .. } | Rotation::UniversalMarkers { .. }
                ) {
                    universals.push((index, constraints.len()));
                }
                anchored_rows(
                    joint,
                    settings.full_marker_rows,
                    previous,
                    dt,
                    &mut constraints,
                )
                .map_err(|()| fail)?;
                // GetReaction1 and GetReaction2 of ChLinkLockLock, ChLinkMateFix, ChLinkLockSpherical,
                // ChLinkMateSpherical and ChLinkLockRevolute, as world loads on both bodies.
                if rotation.reports_multipliers() {
                    links.push(link::LinkRows {
                        index,
                        start,
                        count: constraints.len() - start,
                    });
                }
            }
            Joint::Screw { .. } => {
                screw::append(joint, previous, dt, &mut constraints).map_err(|()| fail)?
            }
            Joint::Slide { .. } | Joint::RevolutePrismatic { .. } => {
                slide::append(joint, previous, dt, &mut constraints).map_err(|()| fail)?
            }
            Joint::RevoluteSpherical { .. } => {
                let compiled = settings.compiled_revolute_spherical;
                rev_sph::append(joint, previous, dt, compiled, &mut constraints)
                    .map_err(|()| fail)?
            }
            // The place of a removed joint, whose bodies were fixed or removed since.
            Joint::MotionImposed(link)
                if joint.is_detached()
                    && [link.a, link.b]
                        .iter()
                        .all(|&i| previous.get(i).is_some_and(|b| b.fixed)) =>
            {
                continue
            }
            Joint::MotionImposed(link) => {
                motion_imposed::append(
                    link,
                    previous,
                    settings.time,
                    dt,
                    link_speed,
                    &mut constraints,
                )
                .map_err(|()| fail)?;
                links.push(link::LinkRows {
                    index,
                    start,
                    count: constraints.len() - start,
                });
                continue;
            }
            Joint::RotationSpeed(link) => {
                motor_rotation::append(
                    link,
                    previous,
                    settings.time,
                    dt,
                    link_speed,
                    &mut constraints,
                )
                .map_err(|()| fail)?;
                links.push(link::LinkRows {
                    index,
                    start,
                    count: constraints.len() - start,
                });
                continue;
            }
            Joint::Marker(link) => {
                marker::append(
                    link,
                    previous,
                    settings.time,
                    dt,
                    link_speed,
                    &mut constraints,
                )
                .map_err(|()| fail)?;
                links.push(link::LinkRows {
                    index,
                    start,
                    count: constraints.len() - start,
                });
                continue;
            }
            Joint::RevoluteTranslational { .. } => {
                rev_trans::append(joint, previous, dt, link_speed, &mut constraints)
                    .map_err(|()| fail)?;
                links.push(link::LinkRows {
                    index,
                    start,
                    count: constraints.len() - start,
                });
                // The rows are already clamped like ChLink::IntLoadConstraint_C.
                continue;
            }
            Joint::Drive(drive) => {
                // The last successful step selects the loaded flank on angled
                // racks. Newly added drives have no reaction history yet.
                let prior = previous_reactions.get(index).copied().unwrap_or_default();
                drive
                    .append(
                        previous,
                        prior,
                        settings.time,
                        dt,
                        settings.recovery_speed,
                        fresh,
                        &mut constraints,
                    )
                    .map_err(|()| fail)?;
                if constraints.len() != start + 1 {
                    return Err(fail);
                }
                drives.push((index, start));
                // The drive has already limited its position error. Its
                // prescribed velocity (Ct) and friction bounds are separate.
                continue;
            }
            Joint::Prismatic {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                relative,
            } if settings
                .rows_only
                .unwrap_or(settings.recovery_speed.is_none()) =>
            {
                let (first, second) = pair(a, b, previous).ok_or(fail)?;
                if !axis_a.is_finite() || axis_a.norm() < f64::MIN_POSITIVE {
                    return Err(fail);
                }
                let qa = first.frame().rotation;
                let qb = second.frame().rotation;
                let axis = qa.rotate(axis_a.normalized());
                let arm = second.position - first.position;
                // Express the slider center in A's frame. Locked relative
                // rotation lets us eliminate B's anchor lever from these rows.
                let reference = local_a - relative.rotate(local_b);
                let displacement = arm - qa.rotate(reference);
                let basis = perpendiculars(axis);
                sliders.push((index, start, basis, None));
                for n in basis {
                    // Differentiating the rotating transverse directions gives
                    // n · (vB - vA - omegaA x (pB - pA)), including slider travel.
                    let mut jac = row(a, -n);
                    jac.extend(components(6 * a + 3, qa.conjugate().rotate(n.cross(arm))));
                    jac.extend(row(b, n));
                    constraints.push(Constraint::bilateral(jac, displacement.dot(n) / dt));
                }
                angular_rows(
                    Rotation::Locked(relative),
                    [a, b],
                    [qa, qb],
                    dt,
                    &mut constraints,
                )
                .map_err(|()| fail)?;
            }
            Joint::LimitedPrismatic { .. } | Joint::Prismatic { .. } => {
                // The five lock rows use the same marker and default
                // ChSystem recovery clamp as the axial stop rows.
                let (basis, marker) = prismatic::append(
                    joint,
                    previous,
                    dt,
                    &mut constraints,
                    settings.full_marker_rows,
                )
                .map_err(|()| fail)?;
                sliders.push((index, start, basis, Some(marker)));
                let speed = settings.recovery_speed.unwrap_or(0.6);
                for (i, c) in constraints[start..].iter_mut().enumerate() {
                    if !c.bias.is_finite() {
                        return Err(fail);
                    }
                    // A distant stop must retain all positive slack.
                    c.bias = if i < 5 {
                        c.bias.clamp(-speed, speed)
                    } else {
                        c.bias.max(-speed)
                    };
                }
                continue;
            }
            Joint::Guide { body, origin, axis } => {
                let offset = initial(body).ok_or(fail)? - origin;
                if !origin.is_finite() || !axis.norm().is_finite() || axis.norm() == 0.0 {
                    return Err(fail);
                }
                let axis = axis.normalized();
                for n in perpendiculars(axis) {
                    constraints.push(Constraint::bilateral(row(body, n), offset.dot(n) / dt));
                }
            }
        }
        // ChLink::IntLoadConstraint_C limits each C/dt independently at the recovery speed of the system, 0.6 m/s by
        // default: ChSystem sets Qc_do_clamp for the linearized implicit Euler (ChSystem.cpp:1685-1687,
        // ChLinkUniversal.cpp:284-289, ChLinkLock.cpp:1033). A unilateral row must retain positive slack even at limit 0.
        let limit = link_speed;
        let upper = match joint {
            Joint::Distance { mode, .. } | Joint::DistanceAt { mode, .. } if mode != Mode::Rod => {
                f64::INFINITY
            }
            _ => limit,
        };
        for row in &mut constraints[start..] {
            if !row.bias.is_finite() {
                return Err(fail);
            }
            row.bias = row.bias.clamp(-limit, upper);
        }
    }
    if settings.rows_only.is_some() {
        let tail = |&start: &usize| constraints.split_off(start);
        result.rows = starts.iter().rev().map(tail).collect();
        result.rows.reverse();
        return Ok(result);
    }
    let start = constraints.len();
    if let Some((previous, kept)) = history {
        // ChTimestepperEulerImplicitLinearized gathers forces and passes impulses to the solver.
        // Use the active joint map so a sleeping joint cannot shift a later joint's seed.
        let ends = starts.iter().skip(1).chain([&start]);
        for ((&s, &e), &id) in starts.iter().zip(ends).zip(kept) {
            let forces = previous.get(id).and_then(RowMultipliers::of_step);
            if let Some(forces) = forces.filter(|values| values.len() == e - s) {
                for (row, &force) in constraints[s..e].iter_mut().zip(forces) {
                    row.lambda = dt * force;
                }
            }
        }
        settings.chrono_psor.warm_start = true;
        settings.apgd.warm_start = true;
    }
    if let Some(extra) = &mut shafts {
        // Scope the shaft and housing warm start to this projection.
        if extra.warm_start() {
            settings.chrono_psor.warm_start = true;
            settings.jacobi.warm_start = true;
        }
        extra.append(previous, link_speed, &mut inv, &mut free, &mut constraints)?;
    }
    let shaft_end = (free.len(), constraints.len());
    let block = stiffness.and_then(|s| s.block.as_ref());
    if let Some(block) = block {
        block.append(&mut inv, &mut free, &mut constraints);
    }
    let contact_start = constraints.len();
    let mut friction = Vec::new();
    let mut contact_bodies = Vec::new();
    if let Some(&ContactStep {
        material,
        hits,
        feeders,
        feeder_swaps,
        composites,
        ..
    }) = contacts.as_ref()
    {
        // Keep joint row indices stable so motor reactions still address
        // their original rows in the combined solve.
        friction.reserve(hits.len());
        for (index, hit) in hits.iter().enumerate() {
            let first = constraints.len();
            let composite = match composites.get(index) {
                Some(crate::physics::Composite::Nsc(m)) => Some(m),
                _ => None,
            };
            let coefficients = contact::append(
                hit,
                (material, composite),
                previous,
                dt,
                &mut constraints,
                coupled,
            )
            .map_err(|()| StepFailure::Contact([hit.a, hit.b]))?;
            let swapped = feeder_swaps.get(index).copied().unwrap_or(false);
            contact::feed(hit, swapped, feeders, coupled, &mut constraints[first..]);
            if coupled {
                if contact_bodies.is_empty() {
                    contact_bodies.resize(bodies.len(), false);
                }
                contact_bodies[hit.a] = true;
                contact_bodies[hit.b] = true;
            }
            friction.push(coefficients);
        }
    }
    if matches!(solver, Solver::Krylov(_))
        && (shafts.is_some()
            || stiffness.is_some()
            || contact_start != constraints.len()
            || constraints.iter().any(|row| !row.is_bilateral()))
    {
        return Err(StepFailure::UnsupportedKrylov);
    }
    if constraints.is_empty() && stiffness.is_none() {
        for phase in [Phase::Jacobian, Phase::LsSetup, Phase::LsSolve] {
            laps.lap(phase).await?;
        }
        result.distances.extend(
            distances
                .into_iter()
                .map(|(id, _)| (id, DistanceSample::new(joints[id], bodies, 0.))),
        );
        return Ok(result);
    }
    laps.lap(Phase::Jacobian).await?;
    // Stiff loads join the system matrix of the step, as in ChTimestepperEulerImplicitLinearized. The solver of the world then
    // finds the impulses of the limits and contacts only.
    let mut joined = match (stiffness, block) {
        (Some(stiffness), Some(block)) => Some(implicit::Joined::new(
            stiffness,
            block,
            shaft_end.0,
            (&inv, &mut free),
            &constraints,
            contact_start,
        )?),
        _ => None,
    };
    let mut reduced = match stiffness.filter(|_| block.is_none()) {
        Some(stiffness) => Some(
            stiffness
                .reduce(&inv, &mut free, &mut constraints, contact_start)
                .ok_or(StepFailure::SingularSystem)?,
        ),
        None => None,
    };
    let (rows, first_contact) = match (&mut reduced, &mut joined) {
        (_, Some(joined)) => (&mut joined.rows, joined.scalar),
        (Some(reduced), None) => (&mut reduced.rows, reduced.scalar),
        (None, None) => (&mut constraints, contact_start),
    };
    if stiffness.is_some_and(|s| s.has_kr()) && solver == Solver::Apgd && !rows.is_empty() {
        // The line search of the accelerated descent needs a symmetric matrix. Chrono refuses this combination too, and
        // takes a load with mass alone.
        return Err(StepFailure::UnsupportedSolver);
    }
    laps.lap(Phase::LsSetup).await?;
    let (mut velocity, stats) = if rows.is_empty() {
        (free, None)
    } else if let Solver::Krylov(method) = solver {
        (krylov::solve(method, &inv, &free, rows)?, None)
    } else if solver == Solver::Apgd {
        let result = if settings.archived_apgd {
            settings
                .apgd
                .solve_rigid::<true>(&inv, &free, rows, first_contact, &friction)
        } else {
            settings
                .apgd
                .solve_rigid::<false>(&inv, &free, rows, first_contact, &friction)
        }
        .map_err(StepFailure::Solver)?;
        let stats = ApgdSolveStats {
            iterations: result.iterations,
            residual: result.residual,
            converged: result.converged,
        };
        (result.velocity, Some(SolveStats::Apgd(stats)))
    } else if matches!(solver, Solver::PJacobi | Solver::ChronoPsor) {
        let result = if solver == Solver::ChronoPsor {
            settings
                .chrono_psor
                .solve_resistance(&inv, &free, rows, first_contact, &friction)
        } else {
            settings
                .jacobi
                .solve_resistance(&inv, &free, rows, first_contact, &friction)
        }
        .map_err(StepFailure::Solver)?;
        let stats = JacobiSolveStats {
            iterations: result.iterations,
            max_violation: result.max_violation,
            max_delta: result.max_delta,
        };
        let diagnostics = if solver == Solver::ChronoPsor {
            SolveStats::ChronoPsor(stats)
        } else {
            SolveStats::Jacobi(stats)
        };
        (result.velocity, Some(diagnostics))
    } else {
        // ChSolverBB solves every step of a Chrono vehicle, with or without contacts.
        let solution = if solver == Solver::ChronoBb {
            let options = (
                settings.bb_contact.max_iterations,
                !settings.bb_unscaled,
                history.is_some(),
            );
            if settings.full_marker_rows {
                chrono_bb_ordered(
                    options,
                    &inv,
                    &free,
                    rows,
                    first_contact,
                    &friction,
                    Some(previous.len() * 6),
                )
            } else {
                chrono_bb(options, &inv, &free, rows, first_contact, &friction)
            }
        } else if coupled {
            if settings.bb_contact.record_violation {
                result.bb_trace = Some(Default::default());
            }
            Bb {
                tolerance: 1e-11,
                max_iterations: settings.bb_contact.max_iterations,
                precondition: false,
                warm_start: false,
            }
            .solve_contacts_traced(
                &inv,
                &free,
                rows,
                first_contact,
                &friction,
                result.bb_trace.as_mut(),
            )
        } else if contacts.is_some() {
            crate::solver::coulomb::solve_resistance(
                &inv,
                &free,
                rows,
                first_contact,
                &friction,
                1e-9,
                4096,
            )
        } else if solver == Solver::Psor {
            Psor {
                tolerance: VELOCITY_TOLERANCE,
                // A sticking clutch can couple several gear stages to a light brake shaft.
                max_iterations: if shafts.is_some() { 4096 } else { 768 },
                ..Psor::default()
            }
            .solve(&inv, &free, rows)
        } else {
            Bb {
                tolerance: VELOCITY_TOLERANCE,
                max_iterations: 256,
                ..Bb::default()
            }
            .solve(&inv, &free, rows)
        }
        .map_err(StepFailure::Solver)?;
        let chrono_bb_solve = solver == Solver::ChronoBb;
        let stats = (coupled || chrono_bb_solve).then_some(SolveStats::Bb(ContactSolveStats {
            iterations: solution.iterations,
            relative_residual: solution.max_violation,
            converged: solution.converged,
        }));
        // Coupled BB returns the best candidate even at exhaustion. Stacked
        // faces in the disk solver may stall just above the target of 1e-9.
        let velocity = if coupled
            || chrono_bb_solve
            || solution.converged
            || (contacts.is_some() && solution.max_violation <= 1e-7)
        {
            solution.velocity
        } else if contacts.is_none() {
            // Refine near-redundant linkage and shaft rows only. The
            // correction can fail on a singular set of consistent rows
            // (closed loops of revolute joints); continue the projected solve
            // from its impulses then, as ChSolverBB iterates on, and accept
            // it once it meets the tolerance. Contradictory rows stall above
            // it and have no solution.
            match crate::solver::refine(&inv, &free, rows, VELOCITY_TOLERANCE) {
                Some(velocity) => velocity,
                None => {
                    let long = Bb {
                        tolerance: VELOCITY_TOLERANCE,
                        max_iterations: REDUNDANT_BB_ITERATIONS,
                        warm_start: true,
                        ..Bb::default()
                    }
                    .solve(&inv, &free, rows)
                    .map_err(StepFailure::Solver)?;
                    if !(long.converged || long.max_violation <= REDUNDANT_TOLERANCE) {
                        return Err(StepFailure::NoSolution);
                    }
                    long.velocity
                }
            }
        } else {
            return Err(StepFailure::ContactNotConverged);
        };
        (velocity, stats)
    };
    if let Some(reduced) = reduced {
        reduced.finish(&mut constraints);
    }
    if let Some(joined) = joined {
        joined
            .finish(&mut velocity, &mut constraints)
            .ok_or(StepFailure::SingularSystem)?;
        let impulses = constraints[shaft_end.1..contact_start].iter();
        result.block = Some(implicit::BlockSolution {
            unknowns: velocity[shaft_end.0..].to_vec(),
            impulses: impulses.map(|c| c.lambda).collect(),
        });
    }
    laps.lap(Phase::LsSolve).await?;
    if let Some(extra) = shafts {
        extra.finish(
            &velocity[6 * bodies.len()..shaft_end.0],
            &constraints[start..shaft_end.1],
            dt,
        )?;
    }
    // A coupled contact must not switch the rotation update of an
    // unrelated body in the same system.
    for (id, ((body, old), v)) in bodies
        .iter_mut()
        .zip(previous)
        .zip(velocity.as_chunks::<6>().0)
        .enumerate()
    {
        let scatter_rotation = settings.full_marker_rows || contact_bodies.get(id).copied().unwrap_or(false)
            // A newly inserted spinning mesh needs the same quaternion
            // derivative as in free flight, even if other bodies collide.
            || (coupled
                && (old.raw_quaternion().is_some()
                    || (old.mesh.is_some() && old.angular_velocity != Vec3::ZERO)));
        if !body.fixed {
            let velocity = Vec3::new(v[0], v[1], v[2]);
            body.position = old.position + velocity * dt;
            let q = if scatter_rotation {
                contact::rotation(old)
            } else {
                old.frame().rotation
            };
            let omega = Vec3::new(v[3], v[4], v[5]);
            let angle = omega.norm() * dt;
            if !angle.is_finite() {
                return Err(StepFailure::NotFinite);
            }
            if scatter_rotation {
                contact::scatter(body, q, omega, dt);
                if settings.full_marker_rows {
                    body.orientation = body.raw_quaternion().ok_or(StepFailure::NotFinite)?;
                }
            } else {
                body.angular_velocity = q.rotate(omega);
                body.orientation = (q * Quat::from_axis_angle(omega, angle)).normalized();
            }
            body.velocity = velocity;
            if !body.position.is_finite() {
                return Err(StepFailure::NotFinite);
            }
        }
    }
    // The solver returns impulses. Divide by dt to expose the motor force
    // (linear) or torque (angular) in the positive driving direction.
    for (index, row) in drives {
        let effort = constraints[row].lambda / dt;
        if !effort.is_finite() {
            return Err(StepFailure::NotFinite);
        }
        result.drives[index] = effort;
    }
    // ChLinkDistance::GetReaction2().force.x() is positive in tension.
    // A coincident, slack maximum-distance pair contributes no solver row.
    for (index, row) in distances {
        let tension = row.map_or(0., |(start, sign)| -sign * constraints[start].lambda / dt);
        if !tension.is_finite() {
            return Err(StepFailure::NotFinite);
        }
        result
            .distances
            .push((index, DistanceSample::new(joints[index], bodies, tension)));
    }
    for (index, start, [u, v], marker) in sliders {
        let Joint::Prismatic {
            a,
            b,
            local_a,
            local_b,
            relative,
            ..
        } = joints[index].without_stops()
        else {
            unreachable!()
        };
        let rows = &constraints[start..start + 5];
        // Transport the incoming row directions with the guide to the
        // reported pose. The marker formulation applies force at B's
        // marker, whereas the eliminated rows act at its mass center.
        let rotation = bodies[a].frame().rotation * previous[a].frame().rotation.conjugate();
        let transverse = rotation.rotate(-(rows[0].lambda * u + rows[1].lambda * v) / dt);
        let pa = bodies[a].point_to_world(local_a);
        let pb = bodies[b].point_to_world(local_b);
        let lambda = Vec3::new(rows[2].lambda, rows[3].lambda, rows[4].lambda);
        let (couple, origin) = match marker {
            Some(marker) => {
                let basis = bodies[a].frame().rotation * marker;
                let q = basis.conjugate()
                    * (bodies[b].frame().rotation * (relative.normalized().conjugate() * marker));
                (-prismatic::moment(basis, q, lambda) / dt, pb)
            }
            None => (rotation.rotate(-lambda / dt), bodies[b].position),
        };
        // The slider carries marker 1. Each travel stop acts there, just
        // like the transverse lock rows in the full marker formulation.
        let axial = prismatic::stop_force(joints[index], bodies, &constraints[start + 5..], dt);
        let force = transverse + axial;
        let at =
            |point: Vec3| couple + (origin - point).cross(transverse) + (pb - point).cross(axial);
        result.sliders.push((
            index,
            [
                AnchorReaction::new(pa, bodies[a].position, force, at(pa))
                    .map_err(|()| StepFailure::NotFinite)?,
                AnchorReaction::new(pb, bodies[b].position, -force, -at(pb))
                    .map_err(|()| StepFailure::NotFinite)?,
            ],
        ));
    }
    for rows in links {
        let joint = joints[rows.index];
        let reaction = if let Joint::Anchored { .. } = joint {
            // ChLinkLock and ChLinkMateGeneric scatter the multipliers through the Jacobians of the Update that
            // follows the step, at the end pose, and GetFrame2Abs is at that pose too.
            let mut end = Vec::with_capacity(rows.count);
            anchored_rows(joint, settings.full_marker_rows, bodies, dt, &mut end)
                .map_err(|()| StepFailure::NotFinite)?;
            if end.len() != rows.count {
                return Err(StepFailure::NotFinite);
            }
            for (e, c) in end.iter_mut().zip(&constraints[rows.start..]) {
                e.lambda = c.lambda;
            }
            let at_end = link::LinkRows {
                index: rows.index,
                start: 0,
                count: rows.count,
            };
            link::reaction(at_end, joint, bodies, bodies, &end, dt)
        } else {
            link::reaction(rows, joint, previous, bodies, &constraints, dt)
        }
        .map_err(|()| StepFailure::NotFinite)?;
        result.links.push((rows.index, reaction));
    }
    for (index, start) in universals {
        let loads = universal::reactions(joints[index], bodies, &constraints[start..start + 4], dt)
            .map_err(|()| StepFailure::NotFinite)?;
        result.universals.push((index, loads));
    }
    if let Some(ContactStep {
        hits,
        loads,
        reactions,
        ..
    }) = contacts
    {
        contact::accumulate(
            hits,
            &friction,
            &constraints[contact_start..],
            previous,
            dt,
            (loads, reactions),
            coupled,
        )
        .map_err(|()| StepFailure::NotFinite)?;
    }
    let ends = starts.iter().skip(1).chain([&start]);
    result.multipliers = starts
        .iter()
        .zip(ends)
        .zip(joints)
        .map(|((&s, &e), &joint)| {
            let rows = &constraints[s..e];
            let values = rows.iter().map(|c| c.lambda / dt).collect();
            if joint.reports_guide_output() {
                let wrenches = link::world_wrenches(joint.bodies(), previous, rows, dt)
                    .ok_or(StepFailure::NotFinite)?;
                if wrenches
                    .iter()
                    .any(|load| !load.force.is_finite() || !load.torque.is_finite())
                {
                    return Err(StepFailure::NotFinite);
                }
                Ok(RowMultipliers::Guide {
                    values,
                    wrenches: Box::new(wrenches),
                })
            } else {
                Ok(RowMultipliers::Step(values))
            }
        })
        .collect::<Result<_, _>>()?;
    result.stats = stats;
    Ok(result)
}

mod bushing;
mod checkpoint;
pub(crate) mod contact;
mod direct;
#[cfg(test)]
mod distance_tests;
mod gear;
pub(crate) mod implicit;
mod krylov;
mod link;
pub(crate) mod lock;
mod marker;
mod mate;
mod motion_imposed;
mod motor;
mod motor_rotation;
mod prismatic;
mod rev_sph;
mod rev_trans;
mod screw;
mod slide;
mod universal;
mod universal_markers;
mod violation;
pub(crate) mod wrapper;
pub use bushing::{BushingType, LinkBushing};
pub use direct::{DirectLink, DirectPoints, DirectType};
pub use gear::{GearReport, GearSpec, GearState};
pub use link::LinkReaction;
pub(crate) use link::RowMultipliers;
pub use lock::{
    BrakeMode, LinkLock, LinkLockBrake, LinkLockClearance, LinkLockGear, LinkLockPulley,
    LinkLockScrew, LockBodyState, LockCoords, LockForceDof, LockLimitDof, LockMotion, LockState,
    LockType, RotRepresentation,
};
pub use marker::{LineSegment, LinkParameters, MarkerLink, MarkerRule};
pub use mate::{MateLink, MotionLaws};
pub use motion_imposed::MotionImposedLink;
pub(crate) use motion_imposed::{sequence_code, sequence_from_code};
pub use motor::{MotorKind, MotorLink};
pub use motor_rotation::{motor_angle_wrapped, motor_num_turns, RotationSpeedLink};
pub use violation::JointViolation;
pub use wrapper::{KinematicLink, WrapperJoint};
pub use AnchorReaction as UniversalReaction;

// ChSolverBB as Chrono Vehicle uses it. Rolling and spinning resistance are refused:
// ChSolverBB projects sliding friction cones only.
pub(crate) fn chrono_bb(
    (max_iterations, precondition, warm_start): (usize, bool, bool),
    inv: &[f64],
    free: &[f64],
    rows: &mut [crate::solver::Constraint],
    first_contact: usize,
    friction: &[[f64; 3]],
) -> Result<crate::solver::Solution, crate::solver::SolveError> {
    chrono_bb_ordered(
        (max_iterations, precondition, warm_start),
        inv,
        free,
        rows,
        first_contact,
        friction,
        None,
    )
}

// Only the rigid tracked node knows the split between body and shaft columns.
fn chrono_bb_ordered(
    (max_iterations, precondition, warm_start): (usize, bool, bool),
    inv: &[f64],
    free: &[f64],
    rows: &mut [crate::solver::Constraint],
    first_contact: usize,
    friction: &[[f64; 3]],
    rigid: Option<usize>,
) -> Result<crate::solver::Solution, crate::solver::SolveError> {
    use crate::solver::{Bb, BbOptions, Solution, SolveError};
    if friction.iter().any(|f| f[1] != 0. || f[2] != 0.)
        || rows.len() != first_contact + 3 * friction.len()
    {
        return Err(SolveError::InvalidSettings);
    }
    let sliding: Vec<f64> = friction.iter().map(|f| f[0]).collect();
    let solver = Bb {
        max_iterations,
        precondition,
        warm_start,
        ..Bb::chrono_default()
    };
    let (solution, _) = match rigid {
        Some(n) if sliding.is_empty() => solver.solve_rigid(inv, free, rows, n)?,
        _ => solver.solve_chrono(inv, free, rows, &sliding, BbOptions::default())?,
    };
    Ok(Solution {
        velocity: solution.velocity,
        iterations: solution.iterations,
        max_violation: solution.relative_residual,
        converged: solution.converged,
    })
}

/// The rows of one joint, each with its `C` and `Ct`.
pub(crate) type JointRows = Vec<(Constraint, [f64; 2])>;

/// The rows that [project_stiff] builds for each joint, with `C` and `Ct` of the constraint at the pose of `bodies`. A row
/// holds `C / dt + Ct` with the first term inside the recovery speed: the speed zero leaves `Ct`.
pub(crate) fn rows(
    joints: &[Joint],
    reactions: &[f64],
    settings: SolverSettings,
    bodies: &[Body],
) -> Result<Vec<JointRows>, StepFailure> {
    let build = |speed: f64| {
        let settings = SolverSettings {
            recovery_speed: Some(speed),
            rows_only: Some(settings.recovery_speed.is_none()),
            ..settings
        };
        let input = (joints, reactions, None);
        let mut scratch = bodies.to_vec();
        project_stiff(
            (Solver::Psor, settings),
            input,
            None,
            None,
            bodies,
            &mut scratch,
            1.,
        )
        .map(|p| p.rows)
    };
    let split = |(row, rate): (Constraint, Constraint)| {
        // A one-sided row keeps its distance to the limit in the second set too, and its `Ct` is zero.
        let ct = if row.is_unilateral() { 0. } else { rate.bias };
        let c = row.bias - ct;
        (row, [c, ct])
    };
    let (full, rates) = (build(f64::MAX)?, build(0.)?);
    let joint = |(rows, rates): (Vec<_>, Vec<_>)| rows.into_iter().zip(rates).map(split).collect();
    Ok(full.into_iter().zip(rates).map(joint).collect())
}

/// The loads of the [LinkReaction] of a joint at the pose of `bodies` for given multipliers of its [rows]. None for a joint that reports
/// none.
pub(crate) fn link_reaction(
    joint: Joint,
    rows: &mut [Constraint],
    multipliers: &[f64],
    bodies: &[Body],
) -> Option<[AnchorReaction; 2]> {
    joint.link_mounts()?;
    for (row, l) in rows.iter_mut().zip(multipliers) {
        row.lambda = *l;
    }
    let all = link::LinkRows {
        index: 0,
        start: 0,
        count: rows.len(),
    };
    link::reaction(all, joint, bodies, bodies, rows, 1.).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::System;

    fn fixture(position: Vec3) -> System {
        let mut system = System::default();
        let mut ground = Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        system.add_body(ground);
        system.add_body(Body::new(2., position).unwrap());
        system
    }

    #[test]
    fn nearly_aligned_hinge_axes_retain_the_angle_correction() {
        // BMW E90 braking window. In the first case Windows rounded one
        // bit high. In the second, returning the sine would be one bit low.
        let y = 8.52542930853904e-9;
        assert_eq!(hinge_angle(y, 1_f64.next_down(), true), y);
        let y = 5.738465299501207e-9;
        assert_eq!(
            hinge_angle(y, 1_f64.next_down().next_down(), true),
            y.next_up()
        );

        assert_eq!(
            hinge_angle(y, 1_f64.next_down(), false),
            y.atan2(1_f64.next_down())
        );

        // The established formula still selects the quadrant for opposing axes.
        for (sine, cosine) in [(1.0, 0.0), (y, -1.), (1e-6, 1.), (0., -1.)] {
            assert_eq!(hinge_angle(sine, cosine, true), sine.atan2(cosine));
        }
    }

    #[test]
    fn lock_revolute_differentiates_all_five_marker_coordinates() {
        let mut system = System::new(Vec3::ZERO);
        // The disturbance asks for about 1 m/s, above the default recovery clamp of 0.6 m/s: lift the clamp to check
        // the Jacobian against the whole C/dt.
        assert!(system.set_max_penetration_recovery_speed(Some(1e9)));
        let pivot = Frame::new(Vec3::Y, Quat::new(0.5, -0.5, 0.5, 0.5));
        let mut a = Body::new(1., Vec3::X).unwrap();
        let mut b = Body::new(2., -Vec3::Z).unwrap();
        a.orientation = Quat::from_axis_angle(Vec3::Z, 0.4);
        b.orientation = Quat::from_axis_angle(Vec3::X, -0.6);
        let mounts = [a.frame().inverse() * pivot, b.frame().inverse() * pivot];
        system.add_body(a);
        system.add_body(b);
        let joint = Joint::lock_revolute(0, 1, pivot, system.bodies()).unwrap();
        system.joints.push(joint);

        // Disturb both the alignment and the pin position. The solver must
        // cancel C/dt with the derivative of C along its outgoing velocities.
        let body = system.body_mut(0).unwrap();
        body.position += Vec3::new(0.02, -0.03, 0.01);
        body.orientation = Quat::from_axis_angle(Vec3::X + Vec3::Y, 0.13) * body.orientation;
        body.angular_velocity = Vec3::new(1., 2., 3.);
        system.body_mut(1).unwrap().angular_velocity = Vec3::new(-2., 1., 0.5);
        let old = [system.bodies()[0].frame(), system.bodies()[1].frame()];
        let dt = 0.02;
        system.step(dt).unwrap();

        let coordinates = |t: f64| {
            let marker = |i: usize| {
                let solved = &system.bodies()[i];
                let w = solved.angular_velocity;
                Frame::new(
                    old[i].position + t * solved.velocity,
                    Quat::from_axis_angle(w, w.norm() * t) * old[i].rotation,
                ) * mounts[i]
            };
            let rel = marker(1).inverse() * marker(0);
            let p = rel.position;
            [p.x, p.y, p.z, rel.rotation.x, rel.rotation.y]
        };
        let h = 1e-6;
        let (c, plus, minus) = (coordinates(0.), coordinates(h), coordinates(-h));
        for i in 0..5 {
            let residual = c[i] / dt + (plus[i] - minus[i]) / (2. * h);
            assert!(residual.abs() < 2e-9, "row {i} residual {residual}");
        }
    }

    #[test]
    fn spherical_pendulum_uses_parallel_axis_inertia() {
        for solver in [Solver::Psor, Solver::BarzilaiBorwein] {
            let mut system = fixture(Vec3::X);
            system.joint_solver = solver;
            system.gravity = -Vec3::Y * 9.;
            let joint = Joint::spherical(0, 1, Vec3::ZERO, system.bodies()).unwrap();
            system.joints.push(joint);
            system.step(0.001).unwrap();
            let bob = system.body(1).unwrap();
            // Torque -18 Nm, inertia about pivot 1 + 2 kg m².
            assert!((bob.angular_velocity.z + 0.006).abs() < 1e-9);
            assert!((bob.velocity.y + 0.006).abs() < 1e-9);
            for _ in 0..500 {
                system.step(0.001).unwrap();
            }
            let bob = system.body(1).unwrap();
            assert!(bob.position.y < -0.5);
            assert!(bob.frame().transform_point(-Vec3::X).norm() < 1e-5);
        }
    }

    #[test]
    fn revolute_uses_local_inertia_and_only_permits_axis_spin() {
        let mut system = fixture(Vec3::ZERO);
        let body = system.body_mut(1).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
        body.inertia = Vec3::new(2., 3., 4.);
        body.apply_torque(Vec3::new(4., 2., 6.));
        let joint = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, system.bodies()).unwrap();
        system.joints.push(joint);
        system.step(0.1).unwrap();
        let body = system.body(1).unwrap();
        assert!((body.angular_velocity - Vec3::Z * 0.3).norm() < 1e-10);
        let expected = Vec3::new(0.03_f64.cos(), 0.03_f64.sin(), 0.);
        assert!((body.orientation.rotate(Vec3::Z) - expected).norm() < 1e-10);
    }

    #[test]
    fn weld_preserves_initial_transform_and_transmits_torque() {
        let mut system = fixture(Vec3::X);
        system.body_mut(0).unwrap().fixed = false;
        let relative = Quat::from_axis_angle(Vec3::X, 0.7);
        system.body_mut(1).unwrap().orientation = relative;
        let joint = Joint::weld(0, 1, system.bodies()).unwrap();
        system.joints.push(joint);
        system.body_mut(0).unwrap().apply_torque(Vec3::Z * 10.);
        for _ in 0..100 {
            system.step(0.001).unwrap();
        }
        let a = system.body(0).unwrap();
        let b = system.body(1).unwrap();
        assert!(b.angular_velocity.z > 0.);
        assert!((a.angular_velocity - b.angular_velocity).norm() < 1e-9);
        assert!((a.frame().transform_point(Vec3::X) - b.position).norm() < 1e-9);
        assert!(
            ((a.orientation * relative).rotate(Vec3::Y) - b.orientation.rotate(Vec3::Y)).norm()
                < 1e-9
        );
    }

    #[test]
    fn prismatic_locks_orientation_and_rejects_transverse_motion() {
        let mut s = fixture(Vec3::Y);
        s.body_mut(0).unwrap().orientation = Quat::from_axis_angle(Vec3::Z, 0.4);
        let initial = Quat::from_axis_angle(Vec3::X, 0.3);
        let slider = s.body_mut(1).unwrap();
        slider.orientation = initial;
        slider.velocity = Vec3::new(2., 3., 4.);
        slider.apply_torque(Vec3::Y * 10.);
        let guide = Joint::prismatic(0, 1, Vec3::Z, Vec3::X * 3., s.bodies()).unwrap();
        s.joints.push(guide);
        s.step(0.1).unwrap();
        let body = s.body(1).unwrap();
        assert!((body.position - Vec3::new(0.2, 1., 0.)).norm() < 1e-10);
        assert!(body.angular_velocity.norm() < 1e-10);
        assert!((body.orientation.rotate(Vec3::Y) - initial.rotate(Vec3::Y)).norm() < 1e-10);
    }

    #[test]
    fn prismatic_axis_follows_a_rotating_base_after_travel() {
        let mut s = fixture(Vec3::ZERO);
        s.body_mut(0).unwrap().fixed = false;
        let guide = Joint::prismatic(0, 1, Vec3::Y, Vec3::X, s.bodies()).unwrap();
        s.joints.push(guide);
        // Place B a meter down the rail, with the entire assembly rotating.
        s.body_mut(1).unwrap().position = Vec3::X;
        s.body_mut(0).unwrap().angular_velocity = Vec3::Z;
        let slider = s.body_mut(1).unwrap();
        slider.angular_velocity = Vec3::Z;
        slider.velocity = Vec3::Y;
        s.step(0.001).unwrap();
        assert!((s.body(1).unwrap().velocity - Vec3::Y).norm() < 1e-10);
        for _ in 0..250 {
            s.step(0.001).unwrap();
        }
        let (a, b) = (s.body(0).unwrap(), s.body(1).unwrap());
        let local = a.frame().inverse_transform_point(b.position);
        assert!(local.y.abs() < 1e-6 && local.z.abs() < 1e-6);
        assert!((a.angular_velocity - b.angular_velocity).norm() < 1e-9);
        assert!(a.orientation.rotate(Vec3::X).y > 0.1);
    }

    #[test]
    fn drive_reaction_matches_output_force_after_five_slider_rows() {
        for solver in [Solver::Psor, Solver::BarzilaiBorwein] {
            let mut s = fixture(Vec3::ZERO);
            s.joint_solver = solver;
            let bodies = s.bodies();
            let slider = Joint::prismatic(0, 1, Vec3::ZERO, Vec3::X, bodies).unwrap();
            let drive =
                crate::drive::Drive::linear(0, 1, Vec3::ZERO, Vec3::X, 1., None, bodies).unwrap();
            s.joints = vec![slider, Joint::Drive(drive)];
            s.step(0.1).unwrap();
            // A 2 kg mass reaches 1 m/s from rest in 0.1 s.
            assert_eq!(s.drive_reaction(0), None);
            assert!((s.drive_reaction(1).unwrap() - 20.).abs() < 1e-8);
            s.step(0.1).unwrap();
            assert!(s.drive_reaction(1).unwrap().abs() < 1e-8);
        }
    }

    #[test]
    fn rejects_invalid_joint_definitions() {
        let s = fixture(Vec3::ZERO);
        assert!(Joint::weld(0, 0, s.bodies()).is_none());
        assert!(Joint::prismatic(0, 1, Vec3::ZERO, Vec3::ZERO, s.bodies()).is_none());
        assert!(Joint::prismatic(0, 1, Vec3::X * f64::NAN, Vec3::Y, s.bodies()).is_none());
        assert!(Joint::spherical(0, 2, Vec3::ZERO, s.bodies()).is_none());
        assert!(Joint::revolute(0, 1, Vec3::ZERO, Vec3::ZERO, s.bodies()).is_none());
    }
}
