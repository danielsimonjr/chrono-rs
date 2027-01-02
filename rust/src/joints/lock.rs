//! ChLinkLock, its base ChLinkMarkers and the motion functions of ChLinkLockLock, from
//! src/chrono/physics/ChLinkLock.cpp and ChLinkMarkers.cpp.
//!
//! [LinkLock] holds the two markers (frames in the axes of body 1 and body 2), the mask of the seven lock rows
//! x, y, z, e0, e1, e2, e3 ([LinkMask], `ChLinkMaskLF`), the eight [LinkForce] terms, the eight [LinkLimit] terms and,
//! for a ChLinkLockLock, the six motion functions of the imposed relative coordinates. [LinkLock::update] is
//! `ChLinkLock::Update`: it evaluates the relative marker coordinates and their derivatives
//! (`UpdateRelMarkerCoords`), the residuals, Jacobians and known terms of the active rows (`UpdateState`), the
//! Jacobians in the angular velocities of the bodies (`UpdateCqw`) and the forces of the force and limit terms
//! (`UpdateForces`). The markers are fixed on their bodies, as `ChLinkMarkers::Initialize` makes them: their own
//! speeds are zero. C++ body 1 carries marker 1 and C++ body 2 carries marker 2; the relative coordinates are those of
//! marker 1 in the axes of marker 2.
//!
//! Units: metres, radians, seconds, newtons and newton-metres. Quaternions are scalar first.
use crate::{
    functions,
    links::{LinkForce, LinkLimit},
    loads::Modulation,
    math::{Frame, Quat, Vec3},
    physics::link_mask::LinkMask,
    rotation::{
        quat_dt2_from_angle_axis, quat_dt2_from_angles, quat_dt_from_angle_axis,
        quat_dt_from_angles, quat_from_angle_axis, quat_from_angles, AngleSequence,
    },
};

mod brake;
mod clearance;
mod gear;
mod pulley;
mod screw;
pub use brake::{BrakeMode, LinkLockBrake};
pub use clearance::LinkLockClearance;
pub use gear::LinkLockGear;
pub use pulley::LinkLockPulley;
pub use screw::LinkLockScrew;

/// `ChLinkLock::Type`, in the order of the C++ enum.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LockType {
    Lock,
    Spherical,
    PointPlane,
    PointLine,
    Cylindrical,
    Prismatic,
    PlanePlane,
    Oldham,
    Revolute,
    Free,
    Align,
    Parallel,
    Perpend,
    Trajectory,
    Clearance,
    RevolutePrismatic,
}

impl LockType {
    /// All types, in the order of the C++ enum: the index is the C++ value.
    pub const ALL: [Self; 16] = [
        Self::Lock,
        Self::Spherical,
        Self::PointPlane,
        Self::PointLine,
        Self::Cylindrical,
        Self::Prismatic,
        Self::PlanePlane,
        Self::Oldham,
        Self::Revolute,
        Self::Free,
        Self::Align,
        Self::Parallel,
        Self::Perpend,
        Self::Trajectory,
        Self::Clearance,
        Self::RevolutePrismatic,
    ];

    /// The type of the C++ enum value `code`, or None.
    pub fn from_code(code: u32) -> Option<Self> {
        Self::ALL.get(usize::try_from(code).ok()?).copied()
    }

    /// The C++ enum value.
    pub fn code(self) -> u32 {
        Self::ALL.iter().position(|&t| t == self).unwrap_or(0) as u32
    }

    /// The lock mask x, y, z, e0, e1, e2, e3 of `ChLinkLock::BuildLinkType`. TRAJECTORY and CLEARANCE take the
    /// default branch of the C++ switch: every row free.
    pub fn lock_mask(self) -> [bool; 7] {
        let (t, f) = (true, false);
        match self {
            Self::Lock => [t, t, t, f, t, t, t],
            Self::Spherical => [t, t, t, f, f, f, f],
            Self::PointPlane => [f, f, t, f, f, f, f],
            Self::PointLine => [f, t, t, f, f, f, f],
            Self::Revolute => [t, t, t, f, t, t, f],
            Self::Cylindrical => [t, t, f, f, t, t, f],
            Self::Prismatic => [t, t, f, f, t, t, t],
            Self::PlanePlane => [f, f, t, f, t, t, f],
            Self::Oldham => [f, f, t, f, t, t, t],
            Self::Align => [f, f, f, f, t, t, t],
            Self::Parallel => [f, f, f, f, t, t, f],
            Self::Perpend => [f, f, f, f, t, f, t],
            Self::RevolutePrismatic => [f, t, t, f, t, t, f],
            Self::Free | Self::Trajectory | Self::Clearance => [f; 7],
        }
    }

    /// The mask of `Lock(lock)` of the C++ subclass of this type (ChLinkLockRevolute::Lock and the others): the rows
    /// of the free degrees of freedom follow `lock`. None for LOCK, TRAJECTORY and CLEARANCE, which have no such
    /// subclass member.
    pub fn locked_mask(self, lock: bool) -> Option<[bool; 7]> {
        let (t, f, l) = (true, false, lock);
        Some(match self {
            Self::Revolute => [t, t, t, f, t, t, l],
            Self::Spherical => [t, t, t, f, l, l, l],
            Self::Cylindrical => [t, t, l, f, t, t, l],
            Self::Prismatic => [t, t, l, f, t, t, t],
            Self::PointPlane => [l, l, t, f, l, l, l],
            Self::PointLine => [l, t, t, f, l, l, l],
            Self::PlanePlane => [l, l, t, f, t, t, l],
            Self::Oldham => [l, l, t, f, t, t, t],
            Self::Free => [l, l, l, f, l, l, l],
            Self::Align => [l, l, l, f, t, t, t],
            Self::Parallel => [l, l, l, f, t, t, l],
            Self::Perpend => [l, l, l, f, t, l, t],
            Self::RevolutePrismatic => [l, t, t, f, t, t, l],
            Self::Lock | Self::Trajectory | Self::Clearance => return None,
        })
    }
}

/// `ChLinkLockLock::RotRepresentation` of the angular motion functions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RotRepresentation {
    /// One angle (motion function 1) about the motion axis.
    AngleAxis,
    EulerAnglesZxz,
    CardanAnglesZxy,
    CardanAnglesZyx,
    CardanAnglesXyz,
    /// Declared in C++ but not evaluated by `ChLinkLockLock::UpdateTime`; rejected here.
    Rodrigues,
}

impl RotRepresentation {
    /// All values, in the order of the C++ enum.
    pub const ALL: [Self; 6] = [
        Self::AngleAxis,
        Self::EulerAnglesZxz,
        Self::CardanAnglesZxy,
        Self::CardanAnglesZyx,
        Self::CardanAnglesXyz,
        Self::Rodrigues,
    ];

    fn sequence(self) -> Option<AngleSequence> {
        Some(match self {
            Self::EulerAnglesZxz => AngleSequence::EulerZxz,
            Self::CardanAnglesZxy => AngleSequence::CardanZxy,
            Self::CardanAnglesZyx => AngleSequence::CardanZyx,
            Self::CardanAnglesXyz => AngleSequence::CardanXyz,
            Self::AngleAxis | Self::Rodrigues => return None,
        })
    }
}

/// Position, velocity and acceleration of one body (a ChBodyFrame): the angular terms in the body axes, as
/// `GetAngVelLocal` and `GetAngAccLocal`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LockBodyState {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub acceleration: Vec3,
    pub angular_acceleration: Vec3,
}

impl LockBodyState {
    /// A body at rest at `frame`.
    pub fn at_rest(frame: Frame) -> Self {
        Self {
            position: frame.position,
            rotation: frame.rotation,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            acceleration: Vec3::ZERO,
            angular_acceleration: Vec3::ZERO,
        }
    }

    pub(crate) fn valid(&self) -> bool {
        [
            self.position,
            self.velocity,
            self.angular_velocity,
            self.acceleration,
            self.angular_acceleration,
        ]
        .iter()
        .all(|v| v.is_finite())
            && self.rotation.is_finite()
            && (self.rotation.norm() - 1.).abs() <= 1e-10
    }

    /// `GetCoordsysDt().rot`: q' = q (0, w) / 2.
    fn rotation_dt(&self) -> Quat {
        self.rotation * pure(self.angular_velocity) * 0.5
    }

    /// `GetCoordsysDt2().rot`: q'' = q (0, a) / 2 + q' (0, w) / 2.
    fn rotation_dt2(&self) -> Quat {
        self.rotation * pure(self.angular_acceleration) * 0.5
            + self.rotation_dt() * pure(self.angular_velocity) * 0.5
    }
}

fn pure(v: Vec3) -> Quat {
    Quat::from_scalar_vector(0., v)
}

/// The degree of freedom of a [LinkForce] of a lock joint (`ForceD`, `ForceRp`, `ForceX` and the others).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LockForceDof {
    /// Along the line between the marker origins, on `distance - rest length`.
    D,
    /// About the relative rotation axis, on the relative angle.
    Rp,
    X,
    Y,
    Z,
    Rx,
    Ry,
    Rz,
}

/// The degree of freedom of a [LinkLimit] of a lock joint (`LimitX` and the others).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LockLimitDof {
    X,
    Y,
    Z,
    Rx,
    Ry,
    Rz,
    /// The polar (cone) limit of the X axis of marker 1.
    Rp,
    /// The distance between the marker origins.
    D,
}

/// The motion functions of a ChLinkLockLock: the imposed position of marker 1 in marker 2 along X, Y and Z, and the
/// imposed rotation: one angle about `axis` ([RotRepresentation::AngleAxis]) or three angles of an angle set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LockMotion {
    pub x: Modulation,
    pub y: Modulation,
    pub z: Modulation,
    pub ang1: Modulation,
    pub ang2: Modulation,
    pub ang3: Modulation,
    /// Unit axis of the angle-axis motion, in marker 2 axes; Z by default.
    pub axis: Vec3,
    pub representation: RotRepresentation,
}

impl Default for LockMotion {
    /// ChLinkLockLock(): constant zero functions about Z, angle-axis representation.
    fn default() -> Self {
        let zero = Modulation::Constant(0.);
        Self {
            x: zero,
            y: zero,
            z: zero,
            ang1: zero,
            ang2: zero,
            ang3: zero,
            axis: Vec3::Z,
            representation: RotRepresentation::AngleAxis,
        }
    }
}

/// Value, first and second derivative of a motion function at `time` (`GetVal`, `GetDer`, `GetDer2`).
fn derivatives(m: Modulation, time: f64) -> Option<[f64; 3]> {
    let sample = match m {
        Modulation::Constant(v) => functions::constant(v),
        Modulation::Ramp { intercept, slope } => functions::ramp(time, intercept, slope),
        Modulation::Sine {
            amplitude,
            frequency_hz,
            phase,
            shift,
        } => functions::sine(time, amplitude, frequency_hz, phase, shift),
        Modulation::SineStep {
            start,
            end,
            from,
            to,
        } => functions::sine_step(time, start, from, end, to),
    };
    let out = [sample[0], sample[1], sample[2]];
    out.iter().all(|v| v.is_finite()).then_some(out)
}

/// The first and second time derivatives of the rotation `q` of an angle set, with the value, rate and second derivative
/// of each angle. The rotation is a product of three turns about fixed axes; the product rule gives the derivatives.
fn angle_set_derivatives(seq: AngleSequence, angles: [[f64; 3]; 3], q: Quat) -> [Quat; 2] {
    // The axes of the factors of the matrices ChMatrix33::SetFromEulerAnglesZXZ and SetFromCardanAngles.
    let axes = match seq {
        AngleSequence::EulerZxz => [Vec3::Z, Vec3::X, Vec3::Z],
        AngleSequence::CardanZxy => [Vec3::Z, Vec3::X, Vec3::Y],
        AngleSequence::CardanZyx => [-Vec3::Y, Vec3::X, Vec3::Z],
        AngleSequence::CardanXyz => [-Vec3::X, -Vec3::Y, -Vec3::Z],
    };
    let turn = |i: usize| {
        let [a, a_dt, a_dtdt] = angles[i];
        let (s, c) = (0.5 * a).sin_cos();
        let f = Quat::from_scalar_vector(c, axes[i] * s);
        let f_dt = f * pure(axes[i] * (0.5 * a_dt));
        let f_dtdt = f * pure(axes[i] * (0.5 * a_dtdt)) + f_dt * pure(axes[i] * (0.5 * a_dt));
        [f, f_dt, f_dtdt]
    };
    let [a, b, c] = [turn(0), turn(1), turn(2)];
    let product = |i: usize, j: usize, k: usize| a[i] * b[j] * c[k];
    let first = product(1, 0, 0) + product(0, 1, 0) + product(0, 0, 1);
    let second = product(2, 0, 0)
        + product(0, 2, 0)
        + product(0, 0, 2)
        + (product(1, 1, 0) + product(1, 0, 1) + product(0, 1, 1)) * 2.;
    // `q` comes from the matrix of the angle set and can have the other sign.
    let p = product(0, 0, 0);
    let dot = p.w * q.w + p.vector().dot(q.vector());
    let sign = if dot < 0. { -1. } else { 1. };
    [first * sign, second * sign]
}

/// A position and a rotation (a ChCoordsys); for the derivatives the rotation is a quaternion rate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LockCoords {
    pub pos: Vec3,
    pub rot: Quat,
}

impl LockCoords {
    const NORM: Self = Self {
        pos: Vec3::ZERO,
        rot: Quat::IDENTITY,
    };
    const NULL: Self = Self {
        pos: Vec3::ZERO,
        rot: Quat::new(0., 0., 0., 0.),
    };

    fn component(&self, i: usize) -> f64 {
        [
            self.pos.x, self.pos.y, self.pos.z, self.rot.w, self.rot.x, self.rot.y, self.rot.z,
        ][i]
    }
}

/// The values of the last [LinkLock::update]. The vectors of the active rows have one entry for each active row of
/// the mask, in the order x, y, z, e0, e1, e2, e3.
#[derive(Clone, Debug, PartialEq)]
pub struct LockState {
    /// Simulation time of the update (`ChTime`).
    pub time: f64,
    /// `GetRelCoordsys`, `GetRelCoordsysDt`, `GetRelCoordsysDt2`: marker 1 in marker 2.
    pub rel_m: LockCoords,
    pub rel_m_dt: LockCoords,
    pub rel_m_dtdt: LockCoords,
    /// `GetRelAngle`, `GetRelAxis` (Z component kept positive) and `GetRelAngleAxis` (their product).
    pub rel_angle: f64,
    pub rel_axis: Vec3,
    pub rel_rotaxis: Vec3,
    /// `GetRelativeAngVel` and `GetRelativeAngAcc`, in marker 2 axes.
    pub rel_wvel: Vec3,
    pub rel_wacc: Vec3,
    /// `GetDistance` and `GetDistanceDt`.
    pub dist: f64,
    pub dist_dt: f64,
    /// World offset of marker 1 from marker 2 (`PQw`) and its first derivative.
    pub pq_w: Vec3,
    pub pq_w_dt: Vec3,
    /// The imposed relative coordinates of a ChLinkLockLock and their derivatives (identity and zero otherwise).
    pub delta_c: LockCoords,
    pub delta_c_dt: LockCoords,
    pub delta_c_dtdt: LockCoords,
    /// `GetRelCoordsysViolation` and its derivatives: the relative coordinates less the imposed ones.
    pub rel_c: LockCoords,
    pub rel_c_dt: LockCoords,
    pub rel_c_dtdt: LockCoords,
    /// `GetConstraintViolation`, `GetConstraintViolationDt` and `GetConstraintViolationDt2`.
    pub c: Vec<f64>,
    pub c_dt: Vec<f64>,
    pub c_dtdt: Vec<f64>,
    /// `GetCt`, the partial derivative in time, and `GetQc`, the known term of the acceleration rows.
    pub ct: Vec<f64>,
    pub qc: Vec<f64>,
    /// `GetCq1` and `GetCq2`: rows of 7 (position, then the quaternion of the body).
    pub cq1: Vec<[f64; 7]>,
    pub cq2: Vec<[f64; 7]>,
    /// `GetCqw1` and `GetCqw2`: rows of 6 (position, then the angular velocity in body axes).
    pub cqw1: Vec<[f64; 6]>,
    pub cqw2: Vec<[f64; 6]>,
    /// The full seven lock rows before the mask (`Cq1_temp`, `Cq2_temp`, `Q_c_temp`).
    pub cq1_temp: [[f64; 7]; 7],
    pub cq2_temp: [[f64; 7]; 7],
    pub qc_temp: [f64; 7],
    /// `GetAccumulatedForce` and `GetAccumulatedTorque`: the force and torque of the force and limit terms, in the axes
    /// of marker 2; the force acts at marker 1.
    pub c_force: Vec3,
    pub c_torque: Vec3,
}

impl LockState {
    /// True when every value is finite.
    fn is_finite(&self) -> bool {
        let vectors = [
            self.rel_axis,
            self.rel_rotaxis,
            self.rel_wvel,
            self.rel_wacc,
            self.pq_w,
            self.pq_w_dt,
            self.c_force,
            self.c_torque,
        ];
        let coords = [
            self.rel_m,
            self.rel_m_dt,
            self.rel_m_dtdt,
            self.delta_c,
            self.delta_c_dt,
            self.delta_c_dtdt,
            self.rel_c,
            self.rel_c_dt,
            self.rel_c_dtdt,
        ];
        let rows = [&self.c, &self.c_dt, &self.c_dtdt, &self.ct, &self.qc];
        let finite = |v: &f64| v.is_finite();
        [self.time, self.rel_angle, self.dist, self.dist_dt]
            .iter()
            .all(finite)
            && vectors.iter().all(|v| v.is_finite())
            && coords
                .iter()
                .all(|c| c.pos.is_finite() && c.rot.is_finite())
            && rows.iter().all(|r| r.iter().all(finite))
            && [&self.cq1, &self.cq2]
                .iter()
                .all(|m| m.iter().flatten().all(finite))
            && [&self.cqw1, &self.cqw2]
                .iter()
                .all(|m| m.iter().flatten().all(finite))
            && [&self.cq1_temp, &self.cq2_temp]
                .iter()
                .all(|m| m.iter().flatten().all(finite))
            && self.qc_temp.iter().all(finite)
    }
}

impl Default for LockState {
    fn default() -> Self {
        Self {
            time: 0.,
            rel_m: LockCoords::NORM,
            rel_m_dt: LockCoords::NULL,
            rel_m_dtdt: LockCoords::NULL,
            rel_angle: 0.,
            rel_axis: Vec3::ZERO,
            rel_rotaxis: Vec3::ZERO,
            rel_wvel: Vec3::ZERO,
            rel_wacc: Vec3::ZERO,
            dist: 0.,
            dist_dt: 0.,
            pq_w: Vec3::ZERO,
            pq_w_dt: Vec3::ZERO,
            delta_c: LockCoords::NORM,
            delta_c_dt: LockCoords::NULL,
            delta_c_dtdt: LockCoords::NULL,
            rel_c: LockCoords::NORM,
            rel_c_dt: LockCoords::NULL,
            rel_c_dtdt: LockCoords::NULL,
            c: Vec::new(),
            c_dt: Vec::new(),
            c_dtdt: Vec::new(),
            ct: Vec::new(),
            qc: Vec::new(),
            cq1: Vec::new(),
            cq2: Vec::new(),
            cqw1: Vec::new(),
            cqw2: Vec::new(),
            cq1_temp: [[0.; 7]; 7],
            cq2_temp: [[0.; 7]; 7],
            qc_temp: [0.; 7],
            c_force: Vec3::ZERO,
            c_torque: Vec3::ZERO,
        }
    }
}

/// A ChLinkLock (or a ChLinkLockLock with [LinkLock::motion]) between body 1 and body 2.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkLock {
    kind: LockType,
    mask: LinkMask,
    /// Marker 1 in the axes of body 1 and marker 2 in the axes of body 2.
    marker1: Frame,
    marker2: Frame,
    forces: [Option<LinkForce>; 8],
    limits: [Option<LinkLimit>; 8],
    rest_length: f64,
    motion: Option<LockMotion>,
    disabled: bool,
    broken: bool,
    compiled_quirks: bool,
    state: LockState,
    // Additional torque on body 2 per unit axial multiplier, in body axes.
    // Ordinary locks have a pure Z force at marker 1.
    axial_couple: Vec3,
    react: Vec<f64>,
    limit_reactions: [[f64; 2]; 6],
    react_force: Vec3,
    react_torque: Vec3,
}

fn force_index(dof: LockForceDof) -> usize {
    dof as usize
}

fn limit_index(dof: LockLimitDof) -> usize {
    dof as usize
}

impl LinkLock {
    /// A ChLinkLock of type `kind` with both markers at the body origins (`BuildLinkType`). LOCK of the base class
    /// has no motion functions; see [Self::lock_lock].
    pub fn with_type(kind: LockType) -> Self {
        let mut mask = LinkMask::lf();
        mask.set_lock_mask(kind.lock_mask());
        let mut link = Self {
            kind,
            mask,
            marker1: Frame::IDENTITY,
            marker2: Frame::IDENTITY,
            forces: [None; 8],
            limits: [None; 8],
            rest_length: 0.,
            motion: None,
            disabled: false,
            broken: false,
            compiled_quirks: false,
            state: LockState::default(),
            axial_couple: Vec3::ZERO,
            react: Vec::new(),
            limit_reactions: [[0.; 2]; 6],
            react_force: Vec3::ZERO,
            react_torque: Vec3::ZERO,
        };
        link.build_link();
        link
    }

    /// ChLinkLockLock(): a LOCK joint whose relative coordinates follow the motion functions (zero by default).
    pub fn lock_lock() -> Self {
        let mut link = Self::with_type(LockType::Lock);
        link.motion = Some(LockMotion::default());
        link
    }

    /// `BuildLink()`: size the vectors of the active rows; reactions zero.
    fn build_link(&mut self) {
        let n = self.mask.active();
        self.axial_couple = Vec3::ZERO;
        self.react = vec![0.; n];
        self.limit_reactions = [[0.; 2]; 6];
        self.state.c = vec![0.; n];
        self.state.c_dt = vec![0.; n];
        self.state.c_dtdt = vec![0.; n];
        self.state.ct = vec![0.; n];
        self.state.qc = vec![0.; n];
        self.state.cq1 = vec![[0.; 7]; n];
        self.state.cq2 = vec![[0.; 7]; n];
        self.state.cqw1 = vec![[0.; 6]; n];
        self.state.cqw2 = vec![[0.; 6]; n];
    }

    /// `BuildLink(x, y, z, e0, e1, e2, e3)`: a new lock mask; the type is kept.
    pub fn build_link_mask(&mut self, lock: [bool; 7]) {
        self.mask.set_lock_mask(lock);
        self.build_link();
    }

    /// `ChangeType`: the mask of `kind`, and every limit removed.
    pub fn change_type(&mut self, kind: LockType) {
        self.kind = kind;
        self.build_link_mask(kind.lock_mask());
        self.limits = [None; 8];
    }

    /// `GetType` (the type of `BuildLinkType`).
    pub fn lock_type(&self) -> LockType {
        self.kind
    }

    /// `GetMask`.
    pub fn mask(&self) -> &LinkMask {
        &self.mask
    }

    /// `Initialize(body1, body2, frame)` of ChLinkMarkers: both markers at the world frame `frame`.
    pub fn initialize(
        &mut self,
        body1: &LockBodyState,
        body2: &LockBodyState,
        frame: Frame,
    ) -> bool {
        self.initialize_frames(body1, body2, false, frame, frame)
    }

    /// `Initialize(body1, body2, rel_frames, frame1, frame2)`: the markers at `frame1` and `frame2`, in the axes of
    /// their bodies when `rel_frames`, otherwise in world axes. Rejected unchanged for an invalid body or frame.
    pub fn initialize_frames(
        &mut self,
        body1: &LockBodyState,
        body2: &LockBodyState,
        rel_frames: bool,
        frame1: Frame,
        frame2: Frame,
    ) -> bool {
        if !body1.valid()
            || !body2.valid()
            || [frame1, frame2].iter().any(|f| {
                !f.position.is_finite()
                    || !f.rotation.is_finite()
                    || (f.rotation.norm() - 1.).abs() > 1e-10
            })
        {
            return false;
        }
        let local = |b: &LockBodyState, f: Frame| {
            if rel_frames {
                f
            } else {
                Frame::new(b.position, b.rotation).inverse() * f
            }
        };
        self.marker1 = local(body1, frame1);
        self.marker2 = local(body2, frame2);
        self.set_two_bodies_variables();
        true
    }

    /// `ChLinkMask::SetTwoBodiesVariables`, called by `SetupMarkers`: binding the rows to the two bodies makes every
    /// row valid. Before it the rows are invalid and no row is active, as in C++.
    fn set_two_bodies_variables(&mut self) {
        for i in 0..self.mask.len() {
            if let Some(row) = self.mask.row_mut(i) {
                row.set_valid(true);
            }
        }
        self.build_link();
    }

    /// `GetFrame1Rel` and `GetFrame2Rel` of ChLinkMarkers: the markers in the axes of their bodies.
    pub fn marker_frames(&self) -> [Frame; 2] {
        [self.marker1, self.marker2]
    }

    /// `RebuildLink`: a new lock mask, with marker 2 moved onto the present pose of marker 1 (the Lock members of the
    /// subclasses). Rejected unchanged for an invalid body.
    pub fn rebuild_link(
        &mut self,
        lock: [bool; 7],
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> bool {
        if !body1.valid() || !body2.valid() {
            return false;
        }
        let m1_abs = Frame::new(body1.position, body1.rotation) * self.marker1;
        self.build_link_mask(lock);
        self.marker2 = Frame::new(body2.position, body2.rotation).inverse() * m1_abs;
        true
    }

    /// `Lock(lock)` of the subclass of the type (ChLinkLockRevolute::Lock and the others): lock or free the
    /// degrees of freedom of the joint at the present relative pose. False, unchanged, for a type without the member.
    pub fn lock(&mut self, lock: bool, body1: &LockBodyState, body2: &LockBodyState) -> bool {
        match self.kind.locked_mask(lock) {
            Some(mask) => self.rebuild_link(mask, body1, body2),
            None => false,
        }
    }

    /// `SetDisabled`: every row of the mask disabled or enabled.
    pub fn set_disabled(&mut self, disabled: bool) {
        self.disabled = disabled;
        if self.mask.set_all_disabled(disabled) > 0 {
            self.build_link();
        }
    }

    /// `IsDisabled`.
    pub fn is_disabled(&self) -> bool {
        self.disabled
    }

    /// `SetBroken`: every row of the mask broken or repaired.
    pub fn set_broken(&mut self, broken: bool) {
        self.broken = broken;
        if self.mask.set_all_broken(broken) > 0 {
            self.build_link();
        }
    }

    /// Replay the historical C++ joint where it differs from the current implementation:
    ///
    /// - `LoadConstraintJacobians` returns at once when no row of the mask is active (ChLinkLock.cpp:1584), so the
    ///   limits of a FREE joint have zero Jacobians and no effect ([Self::limit_jacobians]).
    /// - `IntStateScatterReactions` does not step over a locked E0 row (ChLinkLock.cpp:854), so the torque takes the
    ///   rows E0, E1 and E2 in place of E1, E2 and E3, and the limits read the multiplier before their own
    ///   ([Self::int_state_scatter_reactions]).
    /// - Translational stops contribute force but omit its moment about marker 2 (#792).
    /// - The derivatives of the rotation of an angle set ([RotRepresentation]) are the finite differences of
    ///   `QuatDtFromAngleSet` and `QuatDt2FromAngleSet`. The second one (ChRotation.cpp:304) divides once by its step of
    ///   1e-4 and steps by the second derivatives of the angles, so it is near zero ([Self::update_time]).
    ///
    /// False, the default, gives the documented constraint.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The flag of [Self::set_compiled_quirks].
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `IsBroken`.
    pub fn is_broken(&self) -> bool {
        self.broken
    }

    /// `IsActive` of ChLinkBase: neither disabled nor broken.
    pub fn is_active(&self) -> bool {
        !self.disabled && !self.broken
    }

    // The force terms: `ForceD`, `ForceRp`, `ForceX`, ... create an inactive term on first access.

    /// The force term of `dof`, made inactive with zero coefficients on first access.
    pub fn force_mut(&mut self, dof: LockForceDof) -> &mut LinkForce {
        self.forces[force_index(dof)].get_or_insert_with(LinkForce::new)
    }

    /// The force term of `dof`, if one was made.
    pub fn force(&self, dof: LockForceDof) -> Option<&LinkForce> {
        self.forces[force_index(dof)].as_ref()
    }

    /// `ForceD`.
    pub fn force_d(&mut self) -> &mut LinkForce {
        self.force_mut(LockForceDof::D)
    }
    /// `ForceRp`.
    pub fn force_rp(&mut self) -> &mut LinkForce {
        self.force_mut(LockForceDof::Rp)
    }
    /// `ForceX`.
    pub fn force_x(&mut self) -> &mut LinkForce {
        self.force_mut(LockForceDof::X)
    }
    /// `ForceY`.
    pub fn force_y(&mut self) -> &mut LinkForce {
        self.force_mut(LockForceDof::Y)
    }
    /// `ForceZ`.
    pub fn force_z(&mut self) -> &mut LinkForce {
        self.force_mut(LockForceDof::Z)
    }
    /// `ForceRx`.
    pub fn force_rx(&mut self) -> &mut LinkForce {
        self.force_mut(LockForceDof::Rx)
    }
    /// `ForceRy`.
    pub fn force_ry(&mut self) -> &mut LinkForce {
        self.force_mut(LockForceDof::Ry)
    }
    /// `ForceRz`.
    pub fn force_rz(&mut self) -> &mut LinkForce {
        self.force_mut(LockForceDof::Rz)
    }

    /// The limit of `dof`, made inactive with the C++ defaults on first access.
    pub fn limit_mut(&mut self, dof: LockLimitDof) -> &mut LinkLimit {
        self.limits[limit_index(dof)].get_or_insert_with(LinkLimit::new)
    }

    /// The limit of `dof`, if one was made.
    pub fn limit(&self, dof: LockLimitDof) -> Option<&LinkLimit> {
        self.limits[limit_index(dof)].as_ref()
    }

    /// `LimitX`.
    pub fn limit_x(&mut self) -> &mut LinkLimit {
        self.limit_mut(LockLimitDof::X)
    }
    /// `LimitY`.
    pub fn limit_y(&mut self) -> &mut LinkLimit {
        self.limit_mut(LockLimitDof::Y)
    }
    /// `LimitZ`.
    pub fn limit_z(&mut self) -> &mut LinkLimit {
        self.limit_mut(LockLimitDof::Z)
    }
    /// `LimitRx`.
    pub fn limit_rx(&mut self) -> &mut LinkLimit {
        self.limit_mut(LockLimitDof::Rx)
    }
    /// `LimitRy`.
    pub fn limit_ry(&mut self) -> &mut LinkLimit {
        self.limit_mut(LockLimitDof::Ry)
    }
    /// `LimitRz`.
    pub fn limit_rz(&mut self) -> &mut LinkLimit {
        self.limit_mut(LockLimitDof::Rz)
    }
    /// `LimitD`.
    pub fn limit_d(&mut self) -> &mut LinkLimit {
        self.limit_mut(LockLimitDof::D)
    }
    /// `LimitRp`.
    pub fn limit_rp(&mut self) -> &mut LinkLimit {
        self.limit_mut(LockLimitDof::Rp)
    }

    /// The rest length of the distance force [LockForceDof::D], in metres (C++ `d_restlength`, 0 by default).
    pub fn rest_length(&self) -> f64 {
        self.rest_length
    }

    /// Set the rest length of the distance force; a non-finite value is rejected unchanged.
    pub fn set_rest_length(&mut self, length: f64) -> bool {
        length.is_finite() && {
            self.rest_length = length;
            true
        }
    }

    /// `GetNumConstraints`: the active rows of the mask and the active rows of the limits.
    pub fn num_constraints(&self) -> usize {
        self.num_constraints_bilateral() + self.num_constraints_unilateral()
    }

    /// `GetNumConstraintsBilateral`: the active bilateral rows of the mask.
    pub fn num_constraints_bilateral(&self) -> usize {
        self.mask.bilateral_active()
    }

    /// `GetNumConstraintsUnilateral`: the active unilateral rows of the mask and the lower and upper rows of each
    /// active limit of X, Y, Z, Rx, Ry and Rz.
    pub fn num_constraints_unilateral(&self) -> usize {
        self.mask.unilateral_active() + self.limit_rows().len()
    }

    /// The unilateral rows of the limits: (lock row of `Cq_temp`, upper, limit dof), in the C++ order.
    fn limit_rows(&self) -> Vec<(usize, bool, LockLimitDof)> {
        use LockLimitDof::*;
        let mut rows = Vec::new();
        for (dof, temp) in [(X, 0), (Y, 1), (Z, 2), (Rx, 4), (Ry, 5), (Rz, 6)] {
            if let Some(l) = self.limit(dof).filter(|l| l.is_active()) {
                if l.lower_constraint_active() {
                    rows.push((temp, false, dof));
                }
                if l.upper_constraint_active() {
                    rows.push((temp, true, dof));
                }
            }
        }
        rows
    }

    /// The motion functions of a ChLinkLockLock, None for another type.
    pub fn motion(&self) -> Option<&LockMotion> {
        self.motion.as_ref()
    }

    fn set_motion(&mut self, edit: impl FnOnce(&mut LockMotion)) -> bool {
        let Some(motion) = self.motion.as_mut() else {
            return false;
        };
        let mut next = *motion;
        edit(&mut next);
        let valid = [next.x, next.y, next.z, next.ang1, next.ang2, next.ang3]
            .iter()
            .all(|&m| derivatives(m, 0.).is_some());
        valid && {
            *motion = next;
            true
        }
    }

    /// `SetMotionX` of ChLinkLockLock; false, unchanged, for another type or an invalid function.
    pub fn set_motion_x(&mut self, f: Modulation) -> bool {
        self.set_motion(|m| m.x = f)
    }
    /// `SetMotionY`.
    pub fn set_motion_y(&mut self, f: Modulation) -> bool {
        self.set_motion(|m| m.y = f)
    }
    /// `SetMotionZ`.
    pub fn set_motion_z(&mut self, f: Modulation) -> bool {
        self.set_motion(|m| m.z = f)
    }
    /// `SetMotionAng1`: the angle of the angle-axis motion, or the first angle of an angle set.
    pub fn set_motion_ang1(&mut self, f: Modulation) -> bool {
        self.set_motion(|m| m.ang1 = f)
    }
    /// `SetMotionAng2`.
    pub fn set_motion_ang2(&mut self, f: Modulation) -> bool {
        self.set_motion(|m| m.ang2 = f)
    }
    /// `SetMotionAng3`.
    pub fn set_motion_ang3(&mut self, f: Modulation) -> bool {
        self.set_motion(|m| m.ang3 = f)
    }

    /// `SetMotionAxis`: a unit axis; rejected unchanged otherwise.
    pub fn set_motion_axis(&mut self, axis: Vec3) -> bool {
        axis.is_finite() && (axis.norm() - 1.).abs() <= 1e-10 && self.set_motion(|m| m.axis = axis)
    }

    /// `SetRotationRepresentation`. The C++ member tests `rot_rep != A || rot_rep != B || ...`, which holds for every
    /// value, so the compiled class throws for every representation (ChLinkLock.cpp:2068). The documented behaviour,
    /// the default, sets the representation; [RotRepresentation::Rodrigues], which `UpdateTime` does not evaluate, is
    /// rejected. With `compiled_quirks` every call is rejected, as compiled. Rejected calls leave the joint unchanged.
    pub fn set_rotation_representation(
        &mut self,
        representation: RotRepresentation,
        compiled_quirks: bool,
    ) -> bool {
        !compiled_quirks
            && representation != RotRepresentation::Rodrigues
            && self.set_motion(|m| m.representation = representation)
    }

    /// `GetMotionX` and the other motion getters are the fields of [Self::motion]; `GetRotationRepresentation` is
    /// its `representation`.
    pub fn motion_representation(&self) -> Option<RotRepresentation> {
        self.motion.map(|m| m.representation)
    }

    /// The values of the last [Self::update].
    pub fn lock_state(&self) -> &LockState {
        &self.state
    }

    /// `GetVisualModelFrame` of ChLinkMarkers: marker 2 in world axes at the pose of body 2.
    pub fn visual_model_frame(&self, body2: &LockBodyState) -> Frame {
        Frame::new(body2.position, body2.rotation) * self.marker2
    }

    /// `GetConstraintViolation`.
    pub fn constraint_violation(&self) -> &[f64] {
        &self.state.c
    }

    /// `GetConstraintViolationDt`.
    pub fn constraint_violation_dt(&self) -> &[f64] {
        &self.state.c_dt
    }

    /// `GetConstraintViolationDt2`.
    pub fn constraint_violation_dt2(&self) -> &[f64] {
        &self.state.c_dtdt
    }

    /// `GetCq1`.
    pub fn cq1(&self) -> &[[f64; 7]] {
        &self.state.cq1
    }

    /// `GetCq2`.
    pub fn cq2(&self) -> &[[f64; 7]] {
        &self.state.cq2
    }

    /// `GetCqw1`.
    pub fn cqw1(&self) -> &[[f64; 6]] {
        &self.state.cqw1
    }

    /// `GetCqw2`.
    pub fn cqw2(&self) -> &[[f64; 6]] {
        &self.state.cqw2
    }

    /// `GetQc`.
    pub fn qc(&self) -> &[f64] {
        &self.state.qc
    }

    /// `GetCt`.
    pub fn ct(&self) -> &[f64] {
        &self.state.ct
    }

    /// `GetReact`: the multipliers of the active rows of the mask from the last scatter.
    pub fn react(&self) -> &[f64] {
        &self.react
    }

    /// `GetReaction1`: transfer the opposite wrench to marker 1 in its local axes.
    pub fn reaction1(&self) -> (Vec3, Vec3) {
        let rel = self.state.rel_m;
        let to_first = rel.rot.conjugate();
        (
            to_first.rotate(-self.react_force),
            to_first.rotate(rel.pos.cross(self.react_force) - self.react_torque),
        )
    }

    /// `GetReaction2`: the reaction force and torque on body 2 at marker 2, in marker 2 axes, from the last
    /// [Self::int_state_scatter_reactions].
    pub fn reaction2(&self) -> (Vec3, Vec3) {
        (self.react_force, self.react_torque)
    }

    /// `UpdateTime` of ChLinkLock and ChLinkLockLock: the time, and for a ChLinkLockLock the imposed relative
    /// coordinates. As in C++, an active limit on X, Y, Z, Rx, Ry or Rz keeps the imposed coordinates of the last
    /// update. None for a function that is not finite at `time`, with the joint unchanged.
    pub fn update_time(&mut self, time: f64) -> Option<()> {
        if !time.is_finite() {
            return None;
        }
        let Some(m) = self.motion else {
            self.state.time = time;
            return Some(());
        };
        use LockLimitDof::*;
        let limited = [X, Y, Z, Rx, Ry, Rz]
            .iter()
            .any(|&d| self.limit(d).is_some_and(|l| l.is_active()));
        if limited {
            self.state.time = time;
            return Some(());
        }
        let [x, y, z] = [m.x, m.y, m.z].map(|f| derivatives(f, time));
        let (x, y, z) = (x?, y?, z?);
        let pos = |i: usize| Vec3::new(x[i], y[i], z[i]);
        let rot = match m.representation {
            RotRepresentation::AngleAxis => {
                let [a, a_dt, a_dtdt] = derivatives(m.ang1, time)?;
                if a != 0. || a_dt != 0. || a_dtdt != 0. {
                    let q = quat_from_angle_axis(a, m.axis)?;
                    let q_dt = quat_dt_from_angle_axis(q, a_dt, m.axis)?;
                    let q_dtdt = quat_dt2_from_angle_axis(a_dtdt, m.axis, q, q_dt)?;
                    [q, q_dt, q_dtdt]
                } else {
                    [Quat::IDENTITY, LockCoords::NULL.rot, LockCoords::NULL.rot]
                }
            }
            RotRepresentation::Rodrigues => [
                self.state.delta_c.rot,
                self.state.delta_c_dt.rot,
                self.state.delta_c_dtdt.rot,
            ],
            rep => {
                let seq = rep.sequence()?;
                let [a1, a2, a3] = [m.ang1, m.ang2, m.ang3].map(|f| derivatives(f, time));
                let (a1, a2, a3) = (a1?, a2?, a3?);
                let v = |i: usize| Vec3::new(a1[i], a2[i], a3[i]);
                let q = quat_from_angles(seq, v(0))?;
                if self.compiled_quirks {
                    [
                        q,
                        quat_dt_from_angles(seq, v(1), q)?,
                        quat_dt2_from_angles(seq, v(2), q)?,
                    ]
                } else {
                    let [q_dt, q_dtdt] = angle_set_derivatives(seq, [a1, a2, a3], q);
                    [q, q_dt, q_dtdt]
                }
            }
        };
        self.state.time = time;
        self.state.delta_c = LockCoords {
            pos: pos(0),
            rot: rot[0],
        };
        self.state.delta_c_dt = LockCoords {
            pos: pos(1),
            rot: rot[1],
        };
        self.state.delta_c_dtdt = LockCoords {
            pos: pos(2),
            rot: rot[2],
        };
        Some(())
    }

    /// `ChLinkLock::Update(time)` at the body states `body1` and `body2`: [Self::update_time],
    /// `UpdateRelMarkerCoords`, `UpdateState`, `UpdateCqw` and `UpdateForces`. None, with the joint unchanged, for an
    /// invalid body state, a non-finite time or a non-finite result.
    pub fn update(
        &mut self,
        time: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> Option<()> {
        self.update_with(body1, body2, |l| l.update_time(time), Self::update_forces)
    }

    /// The update of a subclass that overrides `UpdateTime` (`before`: the time, the markers and the imposed
    /// coordinates) or `UpdateForces` (`forces`). None, with the joint unchanged, as [Self::update].
    fn update_with(
        &mut self,
        body1: &LockBodyState,
        body2: &LockBodyState,
        before: impl FnOnce(&mut Self) -> Option<()>,
        forces: impl FnOnce(&mut Self),
    ) -> Option<()> {
        if !body1.valid() || !body2.valid() {
            return None;
        }
        let mut next = self.clone();
        before(&mut next)?;
        let known = next.update_rel_marker_coords(body1, body2);
        next.axial_couple = Vec3::ZERO;
        next.update_state(body1, body2, known);
        forces(&mut next);
        (next.state.is_finite() && next.axial_couple.is_finite()).then(|| *self = next)
    }

    /// `UpdateRelMarkerCoords` of ChLinkMarkers, with markers fixed on their bodies.
    fn update_rel_marker_coords(
        &mut self,
        b1: &LockBodyState,
        b2: &LockBodyState,
    ) -> (Quat, Vec3, LockJacobians) {
        let (m1, m2) = (self.marker1, self.marker2);
        let (q1, q2) = (b1.rotation, b2.rotation);
        let (q1_dt, q2_dt) = (b1.rotation_dt(), b2.rotation_dt());
        let (q1_dtdt, q2_dtdt) = (b1.rotation_dt2(), b2.rotation_dt2());
        let (w1, w2) = (b1.angular_velocity, b2.angular_velocity);
        let (a1, a2) = (b1.angular_acceleration, b2.angular_acceleration);
        // Absolute positions, speeds and accelerations of the marker origins.
        let point = |b: &LockBodyState, w: Vec3, a: Vec3, p: Vec3| {
            let r = b.rotation;
            (
                b.position + r.rotate(p),
                b.velocity + r.rotate(w.cross(p)),
                b.acceleration + r.rotate(a.cross(p) + w.cross(w.cross(p))),
            )
        };
        let (p1, p1_dt, p1_dtdt) = point(b1, w1, a1, m1.position);
        let (p2, p2_dt, p2_dtdt) = point(b2, w2, a2, m2.position);
        let pq = p1 - p2;
        let pq_dt = p1_dt - p2_dt;
        let pq_dtdt = p1_dtdt - p2_dtdt;
        let s = &mut self.state;
        s.pq_w = pq;
        s.pq_w_dt = pq_dt;
        s.dist = pq.norm();
        s.dist_dt = pq.normalized().dot(pq_dt);
        let (m1r, m2c) = (m1.rotation, m2.rotation.conjugate());
        let q_bc = m2c * (q2_dt.conjugate() * (q1 * m1r)) + m2c * (q2.conjugate() * (q1_dt * m1r));
        let q_8 = m2c * (q2_dt.conjugate() * (q1_dt * m1r)) * 2.;
        // In body 2 axes: A2^T v, (A2')^T v = (A2^T v) x w2, (A2'')^T v = -a2 x u + w2 x (w2 x u).
        let m2t = |v: Vec3| m2c.rotate(v);
        let local2 = |v: Vec3| q2.conjugate().rotate(v);
        let dt_t = |v: Vec3| local2(v).cross(w2);
        let dtdt_t = |v: Vec3| {
            let u = local2(v);
            -a2.cross(u) + w2.cross(w2.cross(u))
        };
        let q_4 = m2t(dt_t(pq_dt)) * 2.;
        // ChLinkLockLock premultiplies the rotation rows by the conjugate imposed rotation.
        let delta = self.motion.is_some().then(|| s.delta_c.rot.conjugate());
        let jac = lock_jacobians(
            [(m1.position, m1r), (m2.position, m2.rotation)],
            (b1.position, q1),
            (b2.position, q2),
            delta,
        );
        s.rel_m = LockCoords {
            pos: jac.rel_pos,
            rot: jac.rel_rot,
        };
        s.rel_m_dt = LockCoords {
            pos: m2t(dt_t(pq)) + m2t(local2(pq_dt)),
            rot: q_bc,
        };
        s.rel_m_dtdt = LockCoords {
            pos: m2t(dtdt_t(pq)) + m2t(local2(pq_dtdt)) + q_4,
            rot: q_8
                + m2c * (q2_dtdt.conjugate() * (q1 * m1r))
                + m2c * (q2.conjugate() * (q1_dtdt * m1r)),
        };
        // GetAngleAxis of ChQuaternion, then the axis turned to a positive Z component.
        let (mut angle, mut axis) = s.rel_m.rot.angle_axis().unwrap_or((0., Vec3::X));
        if axis.z < 0. {
            axis *= -1.;
            angle = -angle;
        }
        s.rel_angle = angle;
        s.rel_axis = axis;
        s.rel_rotaxis = axis * angle;
        s.rel_wvel = gw_times(s.rel_m.rot, s.rel_m_dt.rot);
        s.rel_wacc = gw_times(s.rel_m.rot, s.rel_m_dtdt.rot);
        (q_8, q_4, jac)
    }

    /// `UpdateState` of ChLinkLock and ChLinkLockLock (the imposed coordinates are the identity for a ChLinkLock):
    /// the full lock rows, then the residuals, derivatives, Jacobians and known terms of the active rows, and
    /// `UpdateCqw`.
    fn update_state(
        &mut self,
        b1: &LockBodyState,
        b2: &LockBodyState,
        (q_8, q_4, jac): (Quat, Vec3, LockJacobians),
    ) {
        let (m1, m2) = (self.marker1, self.marker2);
        let (q1, q2) = (b1.rotation, b2.rotation);
        let (w1, w2) = (b1.angular_velocity, b2.angular_velocity);
        let m2c = m2.rotation.conjugate();
        let s = &mut self.state;
        let (dc, dc_dt, dc_dtdt) = (s.delta_c, s.delta_c_dt, s.delta_c_dtdt);
        let dcc = dc.rot.conjugate();
        let (rel_m, rel_m_dt, rel_m_dtdt) = (s.rel_m, s.rel_m_dt, s.rel_m_dtdt);
        s.rel_c = LockCoords {
            pos: rel_m.pos - dc.pos,
            rot: dcc * rel_m.rot,
        };
        s.rel_c_dt = LockCoords {
            pos: rel_m_dt.pos - dc_dt.pos,
            rot: dc_dt.rot.conjugate() * rel_m.rot + dcc * rel_m_dt.rot,
        };
        s.rel_c_dtdt = LockCoords {
            pos: rel_m_dtdt.pos - dc_dtdt.pos,
            rot: dc_dtdt.rot.conjugate() * rel_m.rot
                + dcc * rel_m_dtdt.rot
                + dc_dt.rot.conjugate() * rel_m_dt.rot * 2.,
        };
        // Markers fixed on their bodies: no marker speed terms; q_AD is zero.
        let ct_temp = LockCoords {
            pos: -dc_dt.pos,
            rot: dc_dt.rot.conjugate() * rel_m.rot,
        };
        // CqxT = [A_m2]^T [A_2]^T.
        let cqxt = |v: Vec3| m2c.rotate(q2.conjugate().rotate(v));
        let (cq1, cq2) = (jac.cq1, jac.cq2);
        let gl1 = gl(q1);
        let gl2 = gl(q2);
        let pq2 = q2.conjugate().rotate(s.pq_w);
        let vt1 = w1.cross(w1.cross(m1.position));
        let vt2 = w2.cross(w2.cross(m2.position));
        let ww2 = w2.cross(w2.cross(pq2));
        let qcx = cqxt(q1.rotate(vt1) - q2.rotate(vt2)) + m2c.rotate(ww2) + q_4 - dc_dtdt.pos;
        let qcr = dcc * q_8
            + dc_dt.rot.conjugate() * rel_m_dt.rot * 2.
            + dc_dtdt.rot.conjugate() * rel_m.rot;
        let qc_temp = [-qcx.x, -qcx.y, -qcx.z, -qcr.w, -qcr.x, -qcr.y, -qcr.z];
        let (rel_c, rel_c_dt, rel_c_dtdt) = (s.rel_c, s.rel_c_dt, s.rel_c_dtdt);
        let (mut c, mut c_dt, mut c_dtdt, mut ct, mut qc) =
            (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let (mut rows1, mut rows2) = (Vec::new(), Vec::new());
        for i in 0..7 {
            if !self.mask.row(i).is_some_and(|r| r.is_active()) {
                continue;
            }
            rows1.push(cq1[i]);
            rows2.push(cq2[i]);
            qc.push(qc_temp[i]);
            c.push(rel_c.component(i));
            c_dt.push(rel_c_dt.component(i));
            c_dtdt.push(rel_c_dtdt.component(i));
            ct.push(ct_temp.component(i));
        }
        s.cqw1 = rows1.iter().map(|r| cqw_row(r, &gl1)).collect();
        s.cqw2 = rows2.iter().map(|r| cqw_row(r, &gl2)).collect();
        s.cq1 = rows1;
        s.cq2 = rows2;
        (s.c, s.c_dt, s.c_dtdt, s.ct, s.qc) = (c, c_dt, c_dtdt, ct, qc);
        s.cq1_temp = cq1;
        s.cq2_temp = cq2;
        s.qc_temp = qc_temp;
        if self.react.len() != s.c.len() {
            self.react = vec![0.; s.c.len()];
        }
    }

    /// `UpdateForces` of ChLinkLock: the sum of the active force terms and of the cushions of the active limits, in
    /// marker 2 axes.
    fn update_forces(&mut self) {
        use LockForceDof as F;
        use LockLimitDof as L;
        let s = &self.state;
        let t = s.time;
        let active = |dof: F| self.force(dof).filter(|f| f.is_active());
        let limit = |dof: L| self.limit(dof).filter(|l| l.is_active());
        let mut force = Vec3::ZERO;
        let mut torque = Vec3::ZERO;
        if let Some(f) = active(F::D) {
            let d = f
                .force_torque(s.dist - self.rest_length, s.dist_dt, t)
                .unwrap_or(f64::NAN);
            force += s.rel_m.pos.normalized() * d;
        }
        if let Some(f) = active(F::Rp) {
            let tor = f.force_torque(s.rel_angle, 0., t).unwrap_or(f64::NAN);
            torque += s.rel_axis * tor;
            let tor = f.force_torque(0., s.rel_wvel.norm(), t).unwrap_or(f64::NAN);
            torque += s.rel_wvel.normalized() * tor;
        }
        let term = |dof: F, x: f64, v: f64| {
            active(dof).map_or(0., |f| f.force_torque(x, v, t).unwrap_or(f64::NAN))
        };
        let (p, p_dt) = (s.rel_m.pos, s.rel_m_dt.pos);
        force += Vec3::new(
            term(F::X, p.x, p_dt.x),
            term(F::Y, p.y, p_dt.y),
            term(F::Z, p.z, p_dt.z),
        );
        let (r, w) = (s.rel_rotaxis, s.rel_wvel);
        torque += Vec3::new(
            term(F::Rx, r.x, w.x),
            term(F::Ry, r.y, w.y),
            term(F::Rz, r.z, w.z),
        );
        let cushion = |dof: L, x: f64, v: f64| {
            limit(dof).map_or(0., |l| l.force_torque(x, v).unwrap_or(f64::NAN))
        };
        let mut lf = Vec3::new(
            cushion(L::X, p.x, p_dt.x),
            cushion(L::Y, p.y, p_dt.y),
            cushion(L::Z, p.z, p_dt.z),
        );
        if let Some(l) = limit(L::D) {
            lf += p.normalized() * l.force_torque(s.dist, s.dist_dt).unwrap_or(f64::NAN);
        }
        let mut lt = Vec3::new(
            cushion(L::Rx, r.x, w.x),
            cushion(L::Ry, r.y, w.y),
            cushion(L::Rz, r.z, w.z),
        );
        if let Some(l) = limit(L::Rp) {
            let q = s.rel_m.rot;
            // VaxisXfromQuat, VangleYZplaneNorm and VangleRX of the C++ math library.
            let arm = Vec3::new(
                (q.w.powi(2) + q.x.powi(2)) * 2. - 1.,
                ((q.x * q.y) + (q.w * q.z)) * 2.,
                ((q.x * q.z) - (q.w * q.y)) * 2.,
            );
            // Rounding can put the first component above one: the arc cosine is then zero, not NaN.
            let zenith = arm.x.clamp(-1., 1.).acos();
            let projected = Vec3::new(0., arm.y, arm.z);
            let unit = projected.normalized();
            let polar = if unit.x == 1. {
                0.
            } else {
                unit.y.clamp(-1., 1.).acos()
            };
            let axis = Vec3::X.cross(projected).normalized();
            let speed = axis.dot(w);
            lt += axis * l.polar_force(zenith, speed, polar).unwrap_or(f64::NAN);
        }
        self.state.c_force = force + lf;
        self.state.c_torque = torque + lt;
    }

    /// `IntStateScatterReactions`: take the multipliers `l` of every row (the active rows of the mask, then the
    /// rows of the limits, [Self::num_constraints] in all) and form the reaction of `GetReaction2`. Rejected
    /// unchanged for a wrong length, a non-finite multiplier or a reaction that overflows.
    pub fn int_state_scatter_reactions(&mut self, l: &[f64]) -> bool {
        let n = self.state.c.len();
        let rows = self.limit_rows();
        if l.len() != n + rows.len() || l.iter().any(|v| !v.is_finite()) {
            return false;
        }
        let s = &self.state;
        let mut force = Vec3::ZERO;
        let mut torque = Vec3::ZERO;
        let mut torque_l = Vec3::ZERO;
        let p = s.rel_m.pos;
        let mut k = 0;
        for i in 0..7 {
            if !self.mask.row(i).is_some_and(|r| r.is_active()) {
                continue;
            }
            let r = l[k];
            match i {
                0 => {
                    force.x = -r;
                    torque.y = -p.z * r;
                    torque.z = p.y * r;
                }
                1 => {
                    force.y = -r;
                    torque.x = p.z * r;
                    torque.z += -p.x * r;
                }
                // The compiled class does not step over E0: E1, E2 and E3 then take the rows and multipliers before.
                3 if self.compiled_quirks => continue,
                2 => {
                    force.z = -r;
                    torque.x += -p.y * r;
                    torque.y += p.x * r;
                    torque_l += self.axial_couple * r;
                }
                3..=6 => {
                    let row = s.cqw2[k];
                    torque_l += Vec3::new(row[3], row[4], row[5]) * r;
                }
                _ => (),
            }
            k += 1;
        }
        torque += self.marker2.rotation.conjugate().rotate(torque_l);
        let mut stop_force = Vec3::ZERO;
        for (j, &(temp, upper, _)) in rows.iter().enumerate() {
            let sign = if upper { 1. } else { -1. };
            let value = l[k + j];
            match temp {
                0 => stop_force.x += sign * value,
                1 => stop_force.y += sign * value,
                2 => stop_force.z += sign * value,
                4 => torque.x += sign * 0.5 * value,
                5 => torque.y += sign * 0.5 * value,
                _ => torque.z += sign * 0.5 * value,
            }
        }
        // A translational stop applies at marker 1. The mask's moment is already in torque.
        force += stop_force;
        if !self.compiled_quirks {
            torque += p.cross(stop_force);
        }
        if !force.is_finite() || !torque.is_finite() {
            return false;
        }
        self.react = l[..n].to_vec();
        self.limit_reactions = [[0.; 2]; 6];
        for (j, &(_, upper, dof)) in rows.iter().enumerate() {
            self.limit_reactions[limit_index(dof)][usize::from(upper)] = l[n + j];
        }
        self.react_force = force;
        self.react_torque = torque;
        true
    }

    /// `IntStateGatherReactions`: the mask multipliers followed by each active lower and upper stop.
    /// The historical compiled class omitted the limit rows before #430.
    pub fn int_state_gather_reactions(&self) -> Vec<f64> {
        let mut result = self.react.clone();
        if !self.compiled_quirks {
            for (_, upper, dof) in self.limit_rows() {
                result.push(self.limit_reactions[limit_index(dof)][usize::from(upper)]);
            }
        }
        result
    }

    /// The Jacobians of the unilateral rows of the active limits (`LoadConstraintJacobians`): body 1 and body 2 rows
    /// of 6, in the order of the multipliers; an upper row is negated.
    pub fn limit_jacobians(
        &self,
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> Vec<[[f64; 6]; 2]> {
        let rows = self.limit_rows();
        if self.compiled_quirks && self.mask.active() == 0 {
            return vec![[[0.; 6]; 2]; rows.len()];
        }
        let (gl1, gl2) = (gl(body1.rotation), gl(body2.rotation));
        rows.into_iter()
            .map(|(temp, upper, _)| {
                let sign = if upper { -1. } else { 1. };
                [
                    cqw_row(&self.state.cq1_temp[temp], &gl1).map(|v| v * sign),
                    cqw_row(&self.state.cq2_temp[temp], &gl2).map(|v| v * sign),
                ]
            })
            .collect()
    }

    /// `IntLoadConstraint_C`: `c` times the residuals of the active rows of the mask (clamped to
    /// `recovery_clamp` when `do_clamp`, from below only for a unilateral row), then the gaps of the limit rows
    /// (clamped from below).
    pub fn int_load_constraint_c(&self, c: f64, do_clamp: bool, recovery_clamp: f64) -> Vec<f64> {
        let s = &self.state;
        let mut out = Vec::with_capacity(self.num_constraints());
        let mut k = 0;
        for i in 0..7 {
            let Some(row) = self.mask.row(i).filter(|r| r.is_active()) else {
                continue;
            };
            let v = c * s.c[k];
            out.push(if !do_clamp {
                v
            } else if row.is_unilateral() {
                v.max(-recovery_clamp)
            } else {
                v.max(-recovery_clamp).min(recovery_clamp)
            });
            k += 1;
        }
        let clamp = if do_clamp { recovery_clamp } else { 1e24 };
        let (p, q) = (s.rel_m.pos, s.rel_m.rot);
        for (temp, upper, dof) in self.limit_rows() {
            let Some(l) = self.limit(dof) else { continue };
            let (value, low, high) = match temp {
                0 => (p.x, l.min(), l.max()),
                1 => (p.y, l.min(), l.max()),
                2 => (p.z, l.min(), l.max()),
                4 => (q.x, (0.5 * l.min()).sin(), (0.5 * l.max()).sin()),
                5 => (q.y, (0.5 * l.min()).sin(), (0.5 * l.max()).sin()),
                _ => (q.z, (0.5 * l.min()).sin(), (0.5 * l.max()).sin()),
            };
            let gap = if upper { high - value } else { -low + value };
            out.push((c * gap).max(-clamp));
        }
        out
    }

    /// `IntLoadConstraint_Ct`: `c` times the partial derivatives in time of the active rows of the mask.
    pub fn int_load_constraint_ct(&self, c: f64) -> Vec<f64> {
        self.state.ct.iter().map(|v| c * v).collect()
    }

    /// `IntLoadResidual_CqL`: `c` times the transposed Jacobians times the multipliers `l` (all rows, as for
    /// [Self::int_state_scatter_reactions]): the generalized forces on body 1 and body 2 (force, then torque in body
    /// axes). None for a wrong length.
    pub fn int_load_residual_cql(
        &self,
        l: &[f64],
        c: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> Option<[[f64; 6]; 2]> {
        let s = &self.state;
        let limits = self.limit_jacobians(body1, body2);
        if l.len() != s.c.len() + limits.len() {
            return None;
        }
        let mut out = [[0.; 6]; 2];
        let rows = s
            .cqw1
            .iter()
            .zip(&s.cqw2)
            .map(|(a, b)| [*a, *b])
            .chain(limits);
        for (row, &lambda) in rows.zip(l) {
            for (body, jac) in row.iter().enumerate() {
                for (o, j) in out[body].iter_mut().zip(jac) {
                    *o += j * lambda * c;
                }
            }
        }
        Some(out)
    }

    /// `IntLoadResidual_F` of ChLinkMarkers: `c` times the accumulated force (at marker 1) and torque of the force and
    /// limit terms, as generalized forces on body 1 and body 2 (force, then torque in body axes).
    pub fn int_load_residual_f(
        &self,
        c: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> [[f64; 6]; 2] {
        let s = &self.state;
        let to_world = |v: Vec3| body2.rotation.rotate(self.marker2.rotation.rotate(v));
        let point = body1.position + body1.rotation.rotate(self.marker1.position);
        let mut out = [[0.; 6]; 2];
        let mut add = |body: usize, b: &LockBodyState, f: Vec3, t_world: Vec3| {
            let t = b.rotation.conjugate().rotate(t_world);
            for (o, v) in out[body].iter_mut().zip([f.x, f.y, f.z, t.x, t.y, t.z]) {
                *o += c * v;
            }
        };
        if s.c_force != Vec3::ZERO {
            let f = to_world(s.c_force);
            add(1, body2, -f, (point - body2.position).cross(-f));
            add(0, body1, f, (point - body1.position).cross(f));
        }
        if s.c_torque != Vec3::ZERO {
            let t = to_world(s.c_torque);
            add(0, body1, Vec3::ZERO, t);
            add(1, body2, Vec3::ZERO, -t);
        }
        out
    }
}

impl LinkLock {
    /// `SupportsCheckpoint`: true unless a limit is active, because the multipliers of the limit rows are not part of
    /// the state vectors.
    pub fn supports_checkpoint(&self) -> bool {
        !self.limits.iter().flatten().any(|l| l.is_active())
    }

    /// `ArchiveOut` of ChLinkLock and ChLinkLockLock, in the binary archive of the port: the type, the lock modes and
    /// the disabled and broken flags of the mask, both markers, the rest length, every force and limit term and the
    /// motion functions, then the state that the next update reads: whether the markers were placed, the imposed
    /// coordinates (an active limit holds them) and the multipliers and reaction of the last scatter. The archive of a
    /// ChLinkLock stores the type, the mask, the rest length and the distance force only, and that of a ChLinkLockLock the
    /// rest length and the motion functions. The port keeps every setting, so that the next [Self::update] of the joint of
    /// [Self::read_archive] gives the same bits. The other values of the last update are not stored.
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = crate::archive::Writer::new(*b"LOCK");
        let ok = (|| {
            w.u8(self.kind.code() as u8)?;
            for i in 0..7 {
                w.u8(self.mask.row(i)?.mode().code())?;
            }
            w.bool(self.disabled)?;
            w.bool(self.broken)?;
            for m in [self.marker1, self.marker2] {
                w.vec3(m.position)?;
                w.quat(m.rotation)?;
            }
            w.f64(self.rest_length)?;
            for f in &self.forces {
                w.bool(f.is_some())?;
                if let Some(f) = f {
                    f.write(&mut w)?;
                }
            }
            for l in &self.limits {
                w.bool(l.is_some())?;
                if let Some(l) = l {
                    l.write(&mut w)?;
                }
            }
            w.bool(self.motion.is_some())?;
            if let Some(m) = self.motion {
                for f in [m.x, m.y, m.z, m.ang1, m.ang2, m.ang3] {
                    f.write(&mut w)?;
                }
                w.vec3(m.axis)?;
                let rep = RotRepresentation::ALL
                    .iter()
                    .position(|&r| r == m.representation)?;
                w.u8(rep as u8)?;
            }
            w.bool(self.compiled_quirks)?;
            w.bool(self.initialized())?;
            let s = &self.state;
            for c in [s.delta_c, s.delta_c_dt, s.delta_c_dtdt] {
                w.vec3(c.pos)?;
                w.quat(c.rot)?;
            }
            w.usize(self.react.len())?;
            for &v in &self.react {
                w.f64(v)?;
            }
            w.vec3(self.react_force)?;
            w.vec3(self.react_torque)?;
            // Older archives end here and have no independent stop multipliers.
            if self.limit_reactions.iter().flatten().any(|&v| v != 0.) {
                for &v in self.limit_reactions.iter().flatten() {
                    w.f64(v)?;
                }
            }
            Some(())
        })();
        debug_assert!(ok.is_some());
        w.finish()
    }

    /// True after [Self::initialize_frames]: the rows of the mask are bound to the two bodies.
    fn initialized(&self) -> bool {
        self.mask.row(0).is_some_and(|r| r.is_valid())
    }

    /// `ArchiveIn`: the joint of [Self::write_archive], or None for a damaged or foreign record.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        use crate::physics::link_mask::ConstraintMode;
        let mut r = crate::archive::Reader::new(bytes, *b"LOCK")?;
        let kind = LockType::from_code(u32::from(r.u8()?))?;
        let mut link = Self::with_type(kind);
        let modes: Vec<ConstraintMode> = (0..7)
            .map(|_| ConstraintMode::from_code(u32::from(r.u8()?)))
            .collect::<Option<_>>()?;
        for (i, mode) in modes.into_iter().enumerate() {
            link.mask.row_mut(i)?.set_mode(mode);
        }
        let (disabled, broken) = (r.bool()?, r.bool()?);
        let mut frame = || -> Option<Frame> {
            let (p, q) = (r.vec3()?, r.quat()?);
            (p.is_finite() && q.is_finite() && (q.norm() - 1.).abs() <= 1e-10).then_some(Frame {
                position: p,
                rotation: q,
            })
        };
        link.marker1 = frame()?;
        link.marker2 = frame()?;
        if !link.set_rest_length(r.f64()?) {
            return None;
        }
        for f in &mut link.forces {
            if r.bool()? {
                *f = Some(LinkForce::read(&mut r)?);
            }
        }
        for l in &mut link.limits {
            if r.bool()? {
                *l = Some(LinkLimit::read(&mut r)?);
            }
        }
        if r.bool()? {
            let mut f = || Modulation::read(&mut r);
            let (x, y, z, ang1, ang2, ang3) = (f()?, f()?, f()?, f()?, f()?, f()?);
            let axis = r.vec3()?;
            let representation = *RotRepresentation::ALL.get(usize::from(r.u8()?))?;
            link.motion = Some(LockMotion::default());
            let ok = link.set_motion(|m| {
                *m = LockMotion {
                    x,
                    y,
                    z,
                    ang1,
                    ang2,
                    ang3,
                    axis,
                    representation,
                }
            });
            if !ok
                || (axis.norm() - 1.).abs() > 1e-10
                || representation == RotRepresentation::Rodrigues
            {
                return None;
            }
        }
        link.compiled_quirks = r.bool()?;
        if r.bool()? {
            link.set_two_bodies_variables();
        }
        link.set_disabled(disabled);
        link.set_broken(broken);
        let mut coords = || {
            Some(LockCoords {
                pos: r.vec3()?,
                rot: r.quat()?,
            })
        };
        link.state.delta_c = coords()?;
        link.state.delta_c_dt = coords()?;
        link.state.delta_c_dtdt = coords()?;
        if (link.state.delta_c.rot.norm() - 1.).abs() > 1e-10 || r.usize()? != link.react.len() {
            return None;
        }
        for v in &mut link.react {
            *v = r.f64()?;
        }
        link.react_force = r.vec3()?;
        link.react_torque = r.vec3()?;
        if !r.done() {
            for v in link.limit_reactions.iter_mut().flatten() {
                *v = r.f64()?;
            }
        }
        r.done().then_some(link)
    }
}

/// The complete lock rows of `ChLinkLock::UpdateRelMarkerCoords` and `UpdateState` for markers fixed on their bodies,
/// in the operation order of the compiled Eigen expressions (ChLinkLock.cpp:410-432 and 2202-2225).
pub(crate) struct LockJacobians {
    /// `relM.pos`: marker 1 origin in the axes of marker 2 (m).
    pub rel_pos: Vec3,
    /// `relM.rot`: marker 1 rotation relative to marker 2.
    pub rel_rot: Quat,
    /// `Cq1_temp` and `Cq2_temp`: the seven lock rows by the seven body coordinates (position, quaternion).
    pub cq1: [[f64; 7]; 7],
    pub cq2: [[f64; 7]; 7],
}

/// [`LockJacobians`] of marker 1 (on body 1) and marker 2 (on body 2), both given in their body frames, at the body
/// poses `body1` and `body2`. `delta` is the conjugate of the imposed rotation `deltaC.rot` of ChLinkLockLock, which
/// premultiplies the rotation blocks (ChLinkLock.cpp:2214-2225); `None` for the other lock joints.
pub(crate) fn lock_jacobians(
    markers: [(Vec3, Quat); 2],
    body1: (Vec3, Quat),
    body2: (Vec3, Quat),
    delta: Option<Quat>,
) -> LockJacobians {
    lock_with_basis(markers, body1, body2, delta, [None; 2])
}

pub(super) fn lock_with_basis(
    markers: [(Vec3, Quat); 2],
    body1: (Vec3, Quat),
    body2: (Vec3, Quat),
    delta: Option<Quat>,
    [basis1, basis2]: [Option<crate::mbd_matrix::Matrix33>; 2],
) -> LockJacobians {
    use crate::mbd_matrix::{
        eigen_mul, eigen_mul44, eigen_mul_packed, star33, star44, Matrix, Matrix33,
    };
    let rot_mat = |q: Quat| -> Matrix33 { Matrix(crate::rotation::raw_quat_matrix(q)) };
    let [(p1, q1), (p2, q2)] = markers;
    let ((x1, qb1), (x2, qb2)) = (body1, body2);
    let r1 = basis1.unwrap_or_else(|| rot_mat(qb1));
    let r2 = basis2.unwrap_or_else(|| rot_mat(qb2));
    let m2 = rot_mat(q2);
    // ChMarker::UpdateState and UpdateRelMarkerCoords.
    let abs1 = x1 + r1 * p1;
    let abs2 = x2 + r2 * p2;
    let local = r2.transpose() * (abs1 - abs2);
    let rel_pos = m2.transpose() * local;
    let rel_rot = cross_q(conj(q2), cross_q(conj(qb2), cross_q(qb1, q1)));
    let (gl1, gl2) = (crate::mbd_matrix::gl(qb1), crate::mbd_matrix::gl(qb2));
    let cqx_t = eigen_mul(m2.transpose(), r2.transpose());
    let neg = |m: Matrix33| Matrix(m.0.map(|r| r.map(|x| -x)));
    let cq1_rot3 = eigen_mul(eigen_mul(eigen_mul(neg(cqx_t), r1), star33(p1)), gl1);
    // The second term of this sum: rows 0 and 1 of its last product in Eigen packets (`eigen_mul_packed`).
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
    let lead = |q: Quat| match delta {
        Some(d) => eigen_mul44(star44(d), star44(q)),
        None => star44(q),
    };
    let cq1_rot4 = eigen_mul44(
        lead(cross_q(conj(q2), conj(qb2))),
        star44(q1).semi_transpose(),
    );
    let cq2_rot4 = eigen_mul44(
        lead(conj(q2)),
        star44(cross_q(qb1, q1)).semi_transpose().semi_negate(),
    );
    let mut cq1 = [[0.; 7]; 7];
    let mut cq2 = [[0.; 7]; 7];
    for i in 0..3 {
        for j in 0..3 {
            cq1[i][j] = cqx_t.0[i][j];
            cq2[i][j] = -cqx_t.0[i][j];
        }
        for k in 0..4 {
            cq1[i][3 + k] = cq1_rot3.0[i][k];
            cq2[i][3 + k] = cq2_rot3.0[i][k];
        }
    }
    for i in 0..4 {
        for k in 0..4 {
            cq1[3 + i][3 + k] = cq1_rot4.0[i][k];
            cq2[3 + i][3 + k] = cq2_rot4.0[i][k];
        }
    }
    LockJacobians {
        rel_pos,
        rel_rot,
        cq1,
        cq2,
    }
}

/// `ChQuaternion::Cross` in its operation order.
pub(crate) fn cross_q(a: Quat, b: Quat) -> Quat {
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

/// A row of `Cq` in the angular velocity of the body: `Transform_Cq_to_Cqw` and `Transform_Cq_to_Cqw_row`.
pub(crate) fn cqw_row(row: &[f64; 7], gl: &[[f64; 4]; 3]) -> [f64; 6] {
    let mut out = [row[0], row[1], row[2], 0., 0., 0.];
    for colres in 0..3 {
        let mut sum = 0.;
        for col in 0..4 {
            sum += row[col + 3] * gl[colres][col];
        }
        out[3 + colres] = sum * 0.25;
    }
    out
}

/// `ChGwMatrix34(q) * p`.
fn gw_times(q: Quat, p: Quat) -> Vec3 {
    let g = crate::mbd_matrix::gw(q).0;
    let row = |r: [f64; 4]| r[0] * p.w + r[1] * p.x + r[2] * p.y + r[3] * p.z;
    Vec3::new(row(g[0]), row(g[1]), row(g[2]))
}

/// `ChGlMatrix34(q)`, row by row.
fn gl(q: Quat) -> [[f64; 4]; 3] {
    crate::mbd_matrix::gl(q).0
}
