//! `ChVehicleCosimDBPRig` and its two variants: the drawbar-pull rig that
//! drives the chassis of a wheeled or tracked MBS node along X. The rig logic
//! (motor functions, imposed speeds, slip and the running-average filters) is
//! [DbpRig]; [DbpMechanism] adds the ground and carrier bodies with their
//! joints, motor and resistive load to the system of the multibody model,
//! which supplies the carrier speed and the raw drawbar pull at each step.
//! Speeds are in m/s and rad/s, forces in N, times in s.

use super::CosimError;
use crate::drive::Drive;
use crate::filters::RunningAverage;
use crate::joints::Joint;
use crate::loads::{BodyLoad, Modulation};
use crate::math::Vec3;
use crate::physics::{Body, System};

/// Most samples in one drawbar-pull or slip filter: 2^20 values, 8 MiB. The
/// C++ `ChRunningAverage` stores one double per step of its window.
pub const MAX_FILTER_SAMPLES: usize = 1 << 20;

/// The `ConstantFunction` of `ChVehicleCosimDBPRig.cpp`: zero up to `delay`,
/// a linear ramp to `max_value` over `ramp`, then constant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RampToConstant {
    pub max_value: f64,
    pub delay: f64,
    pub ramp: f64,
}

impl RampToConstant {
    pub fn new(max_value: f64, delay: f64, ramp: f64) -> Self {
        Self {
            max_value,
            delay,
            ramp,
        }
    }

    /// `GetVal`.
    pub fn value(&self, t: f64) -> f64 {
        if t <= self.delay {
            return 0.;
        }
        let t1 = t - self.delay;
        if t1 <= self.ramp {
            return self.max_value * t1 / self.ramp;
        }
        self.max_value
    }

    /// `GetDer`.
    pub fn derivative(&self, t: f64) -> f64 {
        if t > self.delay && t <= self.delay + self.ramp {
            self.max_value / self.ramp
        } else {
            0.
        }
    }

    /// Historical C++ `Clone()` before #462: it passes `(delay, ramp, max_value)` to a
    /// constructor that takes `(max_value, delay, ramp)`, so the copy has the
    /// three parameters rotated. `Clone` of this type copies them as they are.
    pub fn clone_compiled(&self) -> Self {
        Self::new(self.delay, self.ramp, self.max_value)
    }
}

/// The `RampFunction` of `ChVehicleCosimDBPRig.cpp`: zero up to `delay`, then
/// growing at `rate` per second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RampFunction {
    pub rate: f64,
    pub delay: f64,
}

impl RampFunction {
    pub fn value(&self, t: f64) -> f64 {
        if t <= self.delay {
            0.
        } else {
            self.rate * (t - self.delay)
        }
    }

    pub fn derivative(&self, t: f64) -> f64 {
        if t > self.delay {
            self.rate
        } else {
            0.
        }
    }
}

/// `ChVehicleCosimDBPRig::GetSlip`: `1 - v / (omega r)` for a carrier speed
/// `lin_vel` (m/s), a wheel speed `ang_vel` (rad/s) and a radius (m); zero
/// for zero rolling speed or wheel speed at most 1e-4 rad/s.
pub fn rig_slip(lin_vel: f64, ang_vel: f64, radius: f64) -> f64 {
    let speed = ang_vel * radius;
    if ang_vel.abs() > 1e-4 && speed != 0. {
        1. - lin_vel / speed
    } else {
        0.0
    }
}

/// `ChVehicleCosimDBPRigImposedSlip::Initialize`: carrier speed (m/s) and
/// wheel speed (rad/s) that give `slip` on a wheel of `radius` (m), for an
/// imposed carrier speed (`SET_LIN_VEL`) or wheel speed (`SET_ANG_VEL`).
pub fn imposed_speeds(
    actuation: ImposedSlipActuation,
    base_vel: f64,
    slip: f64,
    radius: f64,
) -> (f64, f64) {
    match actuation {
        ImposedSlipActuation::SetAngVel => (base_vel * radius * (1.0 - slip), base_vel),
        ImposedSlipActuation::SetLinVel => (base_vel, base_vel / (radius * (1.0 - slip))),
        ImposedSlipActuation::Unknown => (0., 0.),
    }
}

/// `ChVehicleCosimDBPRigImposedSlip::ActuationType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImposedSlipActuation {
    SetLinVel,
    SetAngVel,
    Unknown,
}

impl ImposedSlipActuation {
    /// `GetActuationTypeAsString`.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::SetLinVel => "SET_LIN_VEL",
            Self::SetAngVel => "SET_ANG_VEL",
            Self::Unknown => "UNKNOWN",
        }
    }

    /// `GetActuationTypeFromString`.
    pub fn from_name(name: &str) -> Self {
        match name {
            "SET_LIN_VEL" => Self::SetLinVel,
            "SET_ANG_VEL" => Self::SetAngVel,
            _ => Self::Unknown,
        }
    }
}

/// The two rigs, `ChVehicleCosimDBPRig::Type`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DbpRigKind {
    /// `ChVehicleCosimDBPRigImposedSlip`: a linear motor drives the carrier
    /// and the spindle motor turns the wheel at speeds that give `slip`.
    ImposedSlip {
        actuation: ImposedSlipActuation,
        base_vel: f64,
        slip: f64,
    },
    /// `ChVehicleCosimDBPRigImposedAngVel`: the wheel turns at `ang_vel` and
    /// a resistive force on the carrier grows at `force_rate` (N/s).
    ImposedAngVel { ang_vel: f64, force_rate: f64 },
}

/// A drawbar-pull rig. Build it, adjust the windows and intervals, attach it
/// to an MBS node, which calls [DbpRig::initialize] and then
/// [DbpRig::advance] after every integration substep.
#[derive(Clone, Debug)]
pub struct DbpRig {
    kind: DbpRigKind,
    /// `SetDBPFilterWindow`, default 0.1 s.
    pub dbp_filter_window: f64,
    /// `SetSlipFilterWindow`, default 0.1 s.
    pub slip_filter_window: f64,
    delay: f64,
    ramp: f64,
    wheel_radius: f64,
    lin_vel: f64,
    ang_vel: f64,
    dbp_filter: Option<RunningAverage>,
    slip_filter: Option<RunningAverage>,
    dbp_filtered: f64,
    slip_filtered: f64,
    last_lin_vel: f64,
    last_dbp: f64,
    /// Replay the C++ implementation before #462–464:
    /// the force ramp of the imposed-angular-speed rig starts at the fixed
    /// 0.2 + 0.5 s instead of the end of the ramping intervals, and an imposed
    /// carrier speed with slip 1 or a zero radius divides by zero.
    pub compiled_quirks: bool,
}

impl DbpRig {
    /// Reject a nonfinite speed, slip or rate before storing the immutable
    /// rig kind. The Wasm constructor makes the same check before replacing
    /// the current rig, independently of the compatibility setting.
    pub fn new(kind: DbpRigKind) -> Option<Self> {
        let ok = match kind {
            DbpRigKind::ImposedSlip { base_vel, slip, .. } => {
                base_vel.is_finite() && slip.is_finite()
            }
            DbpRigKind::ImposedAngVel {
                ang_vel,
                force_rate,
            } => ang_vel.is_finite() && force_rate.is_finite(),
        };
        ok.then_some(Self {
            kind,
            dbp_filter_window: 0.1,
            slip_filter_window: 0.1,
            delay: 0.2,
            ramp: 0.5,
            wheel_radius: 0.,
            lin_vel: 0.,
            ang_vel: 0.,
            dbp_filter: None,
            slip_filter: None,
            dbp_filtered: 0.,
            slip_filtered: 0.,
            last_lin_vel: 0.,
            last_dbp: 0.,
            compiled_quirks: false,
        })
    }

    pub fn kind(&self) -> DbpRigKind {
        self.kind
    }

    /// `SetRampingIntervals`. Rejects negative or nonfinite intervals.
    pub fn set_ramping_intervals(&mut self, delay: f64, ramp: f64) -> bool {
        let ok = delay >= 0. && ramp >= 0. && (delay + ramp).is_finite();
        if ok {
            self.delay = delay;
            self.ramp = ramp;
        }
        ok
    }

    /// `GetTimeDelay`: delay plus ramp, after which the rig writes output.
    pub fn time_delay(&self) -> f64 {
        self.delay + self.ramp
    }

    /// `Initialize(chassis, wheel_radius, step_size)`. A filter window of
    /// less than half a step rounds to zero samples and is invalid, as are
    /// windows longer than [MAX_FILTER_SAMPLES] steps. Requires positive
    /// radius and step, and finite commands. On error the rig is unchanged.
    pub fn initialize(&mut self, wheel_radius: f64, step_size: f64) -> Result<(), CosimError> {
        if step_size.partial_cmp(&0.) != Some(std::cmp::Ordering::Greater)
            || !wheel_radius.is_finite()
            || (!self.compiled_quirks && wheel_radius <= 0.)
        {
            return Err(CosimError::Invalid(
                "DBP rig needs a positive step and a positive finite radius",
            ));
        }
        let window = |w: f64| {
            let n = (w / step_size).round();
            (n >= 1. && n <= MAX_FILTER_SAMPLES as f64)
                .then(|| RunningAverage::new(n as usize))
                .flatten()
        };
        let (Some(dbp), Some(slip)) = (
            window(self.dbp_filter_window),
            window(self.slip_filter_window),
        ) else {
            return Err(CosimError::Invalid(
                "DBP rig filter window shorter than half a step or longer than 2^20 steps",
            ));
        };
        let valid_motor = |speed: f64| {
            speed.is_finite()
                && (self.ramp == 0.
                    || ((speed / self.ramp).is_finite() && (speed * self.ramp).is_finite()))
        };
        let (lin, ang) = match self.kind {
            DbpRigKind::ImposedSlip {
                actuation,
                base_vel,
                slip,
            } => {
                let denominator = wheel_radius * (1.0 - slip);
                if !self.compiled_quirks
                    && actuation == ImposedSlipActuation::SetLinVel
                    && (denominator == 0. || !denominator.is_finite())
                {
                    return Err(CosimError::Invalid(
                        "imposed carrier speed needs finite, nonzero radius times (1 - slip)",
                    ));
                }
                let (lin, ang) = imposed_speeds(actuation, base_vel, slip, wheel_radius);
                if !self.compiled_quirks
                    && (!valid_motor(lin) || !valid_motor(ang) || !(ang * wheel_radius).is_finite())
                {
                    return Err(CosimError::Invalid("nonfinite imposed-slip motor command"));
                }
                (lin, ang)
            }
            DbpRigKind::ImposedAngVel { ang_vel, .. } => {
                if !self.compiled_quirks && !valid_motor(ang_vel) {
                    return Err(CosimError::Invalid("nonfinite angular motor command"));
                }
                (0., ang_vel)
            }
        };
        self.wheel_radius = wheel_radius;
        self.lin_vel = lin;
        self.ang_vel = ang;
        self.dbp_filter = Some(dbp);
        self.slip_filter = Some(slip);
        self.dbp_filtered = 0.;
        self.slip_filtered = 0.;
        Ok(())
    }

    /// `GetMotorFunction`: the spindle angular speed command.
    pub fn motor_function(&self) -> RampToConstant {
        RampToConstant::new(self.ang_vel, self.delay, self.ramp)
    }

    /// The carrier speed command of the imposed-slip rig.
    pub fn linear_motor_function(&self) -> Option<RampToConstant> {
        matches!(self.kind, DbpRigKind::ImposedSlip { .. })
            .then(|| RampToConstant::new(self.lin_vel, self.delay, self.ramp))
    }

    /// Initial carrier speed of the imposed-slip rig (`SetPosDt`), zero for
    /// the other rig.
    pub fn initial_carrier_speed(&self) -> f64 {
        match self.kind {
            DbpRigKind::ImposedSlip { .. } => self.lin_vel,
            DbpRigKind::ImposedAngVel { .. } => 0.,
        }
    }

    /// The modulation of the resistive force of the imposed-angular-speed rig.
    pub fn force_function(&self) -> Option<RampFunction> {
        let DbpRigKind::ImposedAngVel { force_rate, .. } = self.kind else {
            return None;
        };
        let delay = if self.compiled_quirks {
            0.2 + 0.5
        } else {
            self.delay + self.ramp
        };
        Some(RampFunction {
            rate: force_rate,
            delay,
        })
    }

    /// `GetDBP` from the physics: minus the linear motor force (imposed slip)
    /// or minus the X component of the resistive force `(-1, 0, 0)` scaled by
    /// the force function at the last update time.
    pub fn raw_dbp(&self, motor_force: f64, update_time: f64) -> f64 {
        match self.force_function() {
            // -(m_force * m_scale).x() with m_force = (-1, 0, 0).
            Some(f) => -(-f.value(update_time)),
            None => -motor_force,
        }
    }

    /// `GetAngVel`: the nominal wheel speed, not the ramped command.
    pub fn ang_vel(&self) -> f64 {
        self.ang_vel
    }

    /// Nominal carrier speed of the imposed-slip rig.
    pub fn nominal_lin_vel(&self) -> f64 {
        self.lin_vel
    }

    /// `GetSlip` at carrier speed `lin_vel`: `1 - v / (omega r)`, zero when
    /// the nominal wheel speed is at most 1e-4 rad/s.
    pub fn slip(&self, lin_vel: f64) -> f64 {
        if self.compiled_quirks && self.ang_vel.abs() > 1e-4 {
            return 1. - lin_vel / (self.ang_vel * self.wheel_radius);
        }
        rig_slip(lin_vel, self.ang_vel, self.wheel_radius)
    }

    /// `Advance`: add the current drawbar pull and slip to the filters.
    /// Without [DbpRig::initialize] it does nothing and returns false.
    pub fn advance(&mut self, lin_vel: f64, dbp: f64) -> bool {
        let slip = self.slip(lin_vel);
        let (Some(fd), Some(fs)) = (&mut self.dbp_filter, &mut self.slip_filter) else {
            return false;
        };
        self.dbp_filtered = fd.add(dbp);
        self.slip_filtered = fs.add(slip);
        self.last_lin_vel = lin_vel;
        self.last_dbp = dbp;
        true
    }

    /// Carrier speed and raw drawbar pull of the last [DbpRig::advance].
    pub fn last_inputs(&self) -> (f64, f64) {
        (self.last_lin_vel, self.last_dbp)
    }

    /// `GetFilteredDBP`.
    pub fn filtered_dbp(&self) -> f64 {
        self.dbp_filtered
    }

    /// `GetFilteredSlip`.
    pub fn filtered_slip(&self) -> f64 {
        self.slip_filtered
    }

    /// One line of `DBP.dat`, as `ChVehicleCosimWheeledMBSNode::OutputData`
    /// writes it at simulation time `time` (s): time, carrier speed (m/s),
    /// nominal wheel speed (rad/s), slip, filtered slip, drawbar pull (N) and
    /// filtered drawbar pull, each in `std::scientific` with precision 7 and
    /// followed by two spaces, then a newline. The values are those of the
    /// last [DbpRig::advance]. `None` before [DbpRig::initialize], for a
    /// non-finite time and before the time delay, where Chrono writes nothing.
    pub fn output_line(&self, time: f64) -> Option<String> {
        self.dbp_filter.as_ref()?;
        if !time.is_finite() || time < self.time_delay() {
            return None;
        }
        let (v, d) = self.last_inputs();
        Some(dbp_output_line([
            time,
            v,
            self.ang_vel,
            self.slip(v),
            self.slip_filtered,
            d,
            self.dbp_filtered,
        ]))
    }
}

/// One line of `DBP.dat` from its seven values (time, carrier speed,
/// nominal wheel speed, slip, filtered slip, drawbar pull and filtered
/// drawbar pull): each in `std::scientific` with precision 7 and followed by
/// two spaces, then a newline.
pub fn dbp_output_line(values: [f64; 7]) -> String {
    scientific_line(&values)
}

/// A line of the results files of the nodes (`results.dat`, `DBP.dat`):
/// each value in `std::scientific` with precision 7 and followed by two
/// spaces, then a newline.
pub(crate) fn scientific_line(values: &[f64]) -> String {
    let mut line = String::new();
    for &x in values {
        line.push_str(&crate::cxx_text::scientific_point(x, 7));
        line.push_str("  ");
    }
    line.push('\n');
    line
}

/// The bodies, joints and load of `ChVehicleCosimDBPRig::Initialize` and of
/// its two variants on the system of an MBS node: a fixed ground body at the
/// origin, then a
/// 10 kg carrier (inertia 1 kg·m² about each axis) at the chassis center of
/// mass, joined to the chassis by a vertical prismatic joint
/// (`ChLinkLockPrismatic`). The imposed-slip rig drives the carrier along X
/// with a speed motor (`ChLinkMotorLinearSpeed`, here a prismatic guide and
/// [Drive::linear_tracked]) from the initial carrier speed; the
/// imposed-angular-speed rig lets it slide on a horizontal prismatic joint
/// against the resistive force `(-1, 0, 0)` of the carrier frame scaled by the
/// force ramp (`ChLoadBodyForce` with a modulation function).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DbpMechanism {
    ground: usize,
    carrier: usize,
    lin_motor: Option<usize>,
    lin_func: Option<RampToConstant>,
    load: Option<usize>,
    force_func: Option<RampFunction>,
}

impl DbpMechanism {
    /// Add the mechanism of the initialized `rig` to `sys`, joined to the
    /// body `chassis`. On error `sys` is unchanged.
    pub fn attach(sys: &mut System, chassis: usize, rig: &DbpRig) -> Result<Self, CosimError> {
        let at = sys
            .body(chassis)
            .ok_or(CosimError::Invalid("rig chassis body"))?
            .position;
        let body = |mass: f64, pos: Vec3| {
            let mut b = Body::new(mass, pos).map_err(|_| CosimError::Invalid("rig body"))?;
            b.inertia = Vec3::splat(1.);
            Ok::<Body, CosimError>(b)
        };
        // Build on a copy, so that a refused joint leaves the system as it was.
        let mut next = sys.clone();
        let mut ground = body(1., Vec3::ZERO)?;
        ground.fixed = true;
        let ground = next.add_body(ground);
        let carrier = next.add_body(body(10., at)?);
        let vertical = Joint::prismatic(carrier, chassis, at, Vec3::Z, next.bodies())
            .ok_or(CosimError::Invalid("rig vertical joint"))?;
        next.joints.push(vertical);
        let mut out = Self {
            ground,
            carrier,
            lin_motor: None,
            lin_func: None,
            load: None,
            force_func: None,
        };
        match rig.kind() {
            DbpRigKind::ImposedSlip { .. } => {
                if let Some(b) = next.body_mut(carrier) {
                    b.velocity = Vec3::new(rig.initial_carrier_speed(), 0., 0.);
                }
                let guide = Joint::prismatic(ground, carrier, at, Vec3::X, next.bodies())
                    .ok_or(CosimError::Invalid("rig carrier joint"))?;
                let motor =
                    Drive::linear_tracked(ground, carrier, at, Vec3::X, 0., 0.6, next.bodies())
                        .ok_or(CosimError::Invalid("rig carrier motor"))?;
                next.joints.push(guide);
                next.joints.push(Joint::Drive(motor));
                out.lin_motor = Some(next.joints.len() - 1);
                out.lin_func = rig.linear_motor_function();
            }
            DbpRigKind::ImposedAngVel { .. } => {
                let guide = Joint::prismatic(carrier, ground, at, Vec3::X, next.bodies())
                    .ok_or(CosimError::Invalid("rig carrier joint"))?;
                next.joints.push(guide);
                // Direction (-1, 0, 0) and point VNULL, both in the carrier frame.
                let load = BodyLoad {
                    body: carrier,
                    vector: Vec3::ZERO,
                    local: true,
                    point: Some(Vec3::ZERO),
                    point_local: true,
                    reaction: None,
                    modulation: Modulation::Constant(1.),
                    compiled_frame: None,
                };
                out.load = Some(next.add_load(load).ok_or(CosimError::Invalid("rig load"))?);
                out.force_func = rig.force_function();
            }
        }
        *sys = next;
        Ok(out)
    }

    /// Index of the fixed ground body.
    pub fn ground(&self) -> usize {
        self.ground
    }

    /// Index of the carrier body.
    pub fn carrier(&self) -> usize {
        self.carrier
    }

    /// Before a step at the system time: the carrier motor speed of the
    /// imposed-slip rig and the resistive force of the other rig. False, with
    /// `sys` unchanged, when the indices do not match `sys`.
    pub fn prepare(&self, sys: &mut System) -> bool {
        let t = sys.time();
        if let (Some(m), Some(f)) = (self.lin_motor, self.lin_func) {
            let Some(Joint::Drive(d)) = sys.joints.get_mut(m) else {
                return false;
            };
            d.set_speed(f.value(t));
        }
        if let (Some(l), Some(f)) = (self.load, self.force_func) {
            let Some(load) = sys.loads.get_mut(l) else {
                return false;
            };
            load.vector = Vec3::new(-f.value(t), 0., 0.);
        }
        true
    }

    /// `ChLinkMotorLinearSpeed::GetMotorForce` of the imposed-slip rig in N,
    /// zero for the other rig.
    pub fn linear_motor_force(&self, sys: &System) -> f64 {
        self.lin_motor
            .and_then(|m| sys.drive_reaction(m))
            .unwrap_or(0.)
    }

    /// Carrier speed along X (m/s) and raw drawbar pull (N, `GetDBP`): minus
    /// the motor force, or the force ramp at the system time, the update that
    /// ended the step.
    pub fn inputs(&self, sys: &System) -> (f64, f64) {
        let v = sys.body(self.carrier).map_or(0., |b| b.velocity.x);
        match self.force_func {
            Some(f) => (v, f.value(sys.time())),
            None => (v, -self.linear_motor_force(sys)),
        }
    }
}
