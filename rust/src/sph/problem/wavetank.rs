//! `ChFsiProblemWavetank` of `src/chrono_fsi/sph/ChFsiProblemSPH.cpp`: a box of fluid with a piston
//! or flap wave maker at its -X end, an optional bottom profile (a beach) and lateral walls or
//! periodic sides.
//!
//! Upstream defect, with the documented behaviour as the default and the compiled one behind
//! `compiled_quirks`: with `SetLateralPeriodicBC(true)` the C++ sets the domain in Y from
//! `(0 + 0.5) d0` to `((Ny - 1) - 0.5) d0` (ChFsiProblemSPH.cpp:1253-1254), one cell inside the
//! outer particles, so the period is `(Ny - 2) d0`, the particles of the first and last row lie
//! outside the domain and the wrap puts them on top of others. A period of `Ny` particles is
//! `Ny d0`: the default domain extends half a cell beyond the outer particles, as in the demos
//! (`cMin.y = -byDim / 2 - initSpace0 / 2` in demo_FSI-SPH_DamBreak.cpp:148).

use super::solids::vector;
use super::{axis_count, cells, checked_product, Error, Grid, Problem, RigidBody, Shape};
use crate::drive::Drive;
use crate::functions::{Interpolator, ScalarFunction};
use crate::geometry::Aabb;
use crate::joints::Joint;
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::build::sample_function;
pub use crate::mbs_yaml::sph::Wavemaker as WavemakerType;
use crate::mbs_yaml::sph::{BcType, WaveTank as Description};
use crate::mbs_yaml::utils::FunctionSpec;
use crate::physics::{Body, System};
use crate::shaft::{MotorFunction, SetpointState};
use std::f64::consts::{FRAC_PI_2, TAU};
use std::rc::Rc;

/// The arguments of `ConstructWaveTank` with those of `SetProfile` and `SetLateralPeriodicBC`.
#[derive(Clone, Copy)]
pub struct WaveTank<'a> {
    pub kind: WavemakerType,
    /// Reference position: the center of the bottom face of the box (m).
    pub pos: Vec3,
    /// Box dimensions (m).
    pub size: Vec3,
    /// Fluid depth above the reference position (m).
    pub depth: f64,
    /// Periodic sides in place of the lateral walls (`SetLateralPeriodicBC`).
    pub periodic: bool,
    /// Whether a wall closes the +X end. A tank without a profile always has one.
    pub end_wall: bool,
    /// `Profile`: the bottom height (m, not negative) at the distance downstream of the wave maker
    /// (m). None is a flat bottom.
    pub profile: Option<&'a dyn Fn(f64) -> f64>,
}

/// The predefined bottom profiles of a wave tank: flat up to `start`, the distance downstream of
/// the wave maker (m), then a beach.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Beach {
    /// `WaveTankRampBeach`: the height `slope (x - start)`.
    Ramp { start: f64, slope: f64 },
    /// `WaveTankParabolicBeach`: the height `coefficient sqrt(x - start)`, the coefficient in m^(1/2).
    Parabolic { start: f64, coefficient: f64 },
}

impl Beach {
    /// The bottom height (m) at the distance `x` (m), for [WaveTank::profile].
    pub fn height(&self, x: f64) -> f64 {
        match *self {
            Self::Ramp { start, slope } if x > start => slope * (x - start),
            Self::Parabolic { start, coefficient } if x > start => coefficient * (x - start).sqrt(),
            _ => 0.,
        }
    }
}

/// The wave maker body of `ConstructWaveTank`: a box, not fixed, with the default mass and inertia
/// of `ChBody` (1 kg and 1 kg m²), and the motor that moves it relative to the fixed ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wavemaker {
    pub kind: WavemakerType,
    /// Box dimensions (m).
    pub size: Vec3,
    /// Position of the body, whose axes are the absolute ones (m).
    pub pos: Vec3,
    /// The frame of the motor: a `ChLinkMotorLinearPosition` along its Z axis (+X) for the piston,
    /// a `ChLinkMotorRotationAngle` about its Z axis (+Y, at the bottom of the tank) for the flap.
    pub motor: Frame,
}

/// A [Wavemaker] and its actuation function (m or rad over s).
#[derive(Clone)]
pub(crate) struct Actuated {
    pub(crate) body: Wavemaker,
    pub(crate) law: Rc<dyn ScalarFunction>,
}

impl std::fmt::Debug for Actuated {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.body.fmt(f)
    }
}

impl PartialEq for Actuated {
    /// Equal bodies with the same function object.
    fn eq(&self, o: &Self) -> bool {
        self.body == o.body && Rc::ptr_eq(&self.law, &o.law)
    }
}

/// A position or angle motor that follows a function of time ([crate::fsi::FsiSystem::add_motor]):
/// the index of its [Joint::Drive] in the multibody system and the function.
#[derive(Clone)]
pub struct FunctionMotor {
    pub drive: usize,
    pub law: Rc<dyn ScalarFunction>,
}

impl std::fmt::Debug for FunctionMotor {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "FunctionMotor({})", self.drive)
    }
}

impl PartialEq for FunctionMotor {
    /// The same joint with the same function object.
    fn eq(&self, o: &Self) -> bool {
        self.drive == o.drive && Rc::ptr_eq(&self.law, &o.law)
    }
}

/// `WavemakerFunction` of `ChParserSphYAML.cpp`: a function of the description after a delay (s),
/// zero before.
struct Delayed {
    delay: f64,
    law: FunctionSpec,
}

impl ScalarFunction for Delayed {
    fn value(&self, t: f64) -> f64 {
        if t >= self.delay {
            sample_function(&self.law, t - self.delay).map_or(f64::NAN, |v| v[0])
        } else {
            0.
        }
    }
}

impl FunctionMotor {
    /// Command the motor for the step that starts at the time of `system`: the value and rate of
    /// the function at that time, which ChSystem::Update stored at the end of the last step.
    /// False, with the system unchanged, for a joint that is not a setpoint motor or a value it
    /// cannot take.
    pub fn command(&self, system: &mut System) -> bool {
        let t = system.time();
        let state = SetpointState {
            value: self.law.value(t),
            rate: self.law.first(t),
            clock: t,
            last_x: t,
            updated: None,
        };
        match system.joints.get_mut(self.drive) {
            Some(Joint::Drive(d)) => d.set_setpoint(state),
            _ => false,
        }
    }
}

impl Wavemaker {
    /// `ChFsiProblemWavetank::Initialize`: add the body and its motor against the fixed body
    /// `ground` to `system`. `law` is the displacement (m) or the angle (rad) over time (s), which
    /// [FunctionMotor::command] gives the motor before each step. Returns the index of the body and
    /// the motor, or None with `system` unchanged.
    pub fn install(
        &self,
        system: &mut System,
        ground: usize,
        law: Rc<dyn ScalarFunction>,
    ) -> Option<(usize, FunctionMotor)> {
        // ChSystem::max_penetration_recovery_speed.
        const RECOVERY_SPEED: f64 = 0.6;
        let mut work = system.clone();
        let mut body = Body::new(1., self.pos).ok()?;
        body.inertia = Vec3::splat(1.);
        let id = work.add_body(body);
        let axis = self.motor.rotation.rotate(Vec3::Z);
        let (at, bodies) = (self.motor.position, work.bodies());
        let (guide, mut drive) = match self.kind {
            WavemakerType::Piston => (
                Joint::prismatic(ground, id, at, axis, bodies)?,
                Drive::linear_position(
                    ground,
                    id,
                    at,
                    axis,
                    MotorFunction::Setpoint(SetpointState::default()),
                    RECOVERY_SPEED,
                    bodies,
                )?,
            ),
            WavemakerType::Flap => (
                // The rows follow the axes of the second body, the ground, as in C++.
                Joint::lock_revolute(id, ground, self.motor, bodies)?,
                // The travel only bounds the angle.
                Drive::angular_steering(ground, id, axis, TAU * (1. - 1e-9), bodies)?,
            ),
        };
        drive.set_stale_residual(false);
        work.joints.extend([guide, Joint::Drive(drive)]);
        let drive = work.joints.len() - 1;
        *system = work;
        Some((id, FunctionMotor { drive, law }))
    }

    /// The name of the body.
    pub fn name(&self) -> &'static str {
        match self.kind {
            WavemakerType::Piston => "internal_wavemaker_piston",
            WavemakerType::Flap => "internal_wavemaker_flap",
        }
    }
}

impl Problem {
    /// `ChFsiProblemWavetank::ConstructWaveTank`: the fluid above the bottom profile, the walls and
    /// the wave maker, which `actuation` moves (m for a piston, rad for a flap, over s) once the
    /// problem is built ([Problem::build_fsi]). Returns the wave maker; with periodic sides the
    /// computational domain is set too.
    pub fn construct_wave_tank(
        &mut self,
        tank: &WaveTank<'_>,
        actuation: Rc<dyn ScalarFunction>,
    ) -> Result<Wavemaker, Error> {
        self.require(Grid::Cartesian)?;
        if !tank.pos.is_finite() || !actuation.value(0.).is_finite() {
            return Err(Error::InvalidInput);
        }
        let (d0, size) = (self.spacing, tank.size);
        let n = [
            axis_count(size.x, d0)?,
            axis_count(size.y, d0)?,
            axis_count(tank.depth, d0)?,
            axis_count(size.z, d0)?,
        ];
        let layers = i64::from(self.layers);
        let side = if tank.periodic { 0 } else { layers };
        // The bottom of every column, before any profile call for a tank that is too large.
        let count = |k: &[i64]| checked_product(k).ok_or(Error::TooLarge);
        self.room(count(&[n[0], n[1], layers])?)?;
        let mut bottom = Vec::with_capacity(n[0] as usize);
        for i in 0..n[0] {
            let z = tank.profile.map_or(0., |f| f(i as f64 * d0));
            if !(z.is_finite() && z >= 0.) {
                return Err(Error::InvalidInput);
            }
            bottom.push(cells(z, d0)?);
        }
        let last = i64::from(bottom.last().copied().unwrap_or(0));
        let end_wall = tank.end_wall || tank.profile.is_none();
        let above = |z0: i64, top: i64| (top - z0).max(0);
        let (mut num_sph, mut num_bce) = (0i64, 0i64);
        let add = |sum: &mut i64, k: &[i64]| -> Result<(), Error> {
            *sum = sum.checked_add(count(k)?).ok_or(Error::TooLarge)?;
            Ok(())
        };
        for &z0 in &bottom {
            let z0 = i64::from(z0);
            add(&mut num_sph, &[n[1], above(z0, n[2])])?;
            add(&mut num_bce, &[n[1], layers])?;
            add(&mut num_bce, &[2, side, above(z0 - layers, n[3] + layers)])?;
        }
        add(&mut num_bce, &[layers, n[1] + 2 * side, layers])?;
        add(&mut num_bce, &[2, layers, side, n[3] + 2 * layers])?;
        if end_wall {
            let height = above(last - layers, n[3] + layers);
            add(&mut num_bce, &[layers, n[1] + 2 * side, height])?;
        }
        self.room(num_sph.checked_add(num_bce).ok_or(Error::TooLarge)?)?;

        // Every index fits in i32: the counts are at most MAX_POINTS.
        let [nx, ny, nzf, nzc] = n.map(|k| k as i32);
        let (nb, side) = (self.layers, side as i32);
        for (ix, &z0) in bottom.iter().enumerate() {
            let ix = ix as i32;
            for iy in 0..ny {
                self.sph.extend((z0..nzf).map(|iz| [ix, iy, iz]));
                self.bce.extend((1..=nb).map(|iz| [ix, iy, z0 - iz]));
            }
            self.side_walls(ix, side, ny, z0 - nb..nzc + nb);
        }
        // Around the wave maker.
        for ix in -nb..0 {
            for iy in -side..ny + side {
                self.bce.extend((1..=nb).map(|iz| [ix, iy, -iz]));
            }
            self.side_walls(ix, side, ny, -nb..nzc + nb);
        }
        if end_wall {
            for ix in nx..nx + nb {
                for iy in -side..ny + side {
                    let z = last as i32 - nb..nzc + nb;
                    self.bce.extend(z.map(|iz| [ix, iy, iz]));
                }
            }
        }
        self.offset_sph = tank.pos - Vec3::new(size.x / 2., size.y / 2., 0.);
        self.offset_bce = self.offset_sph;
        if tank.periodic {
            let edge = if self.compiled_quirks { 0.5 } else { -0.5 };
            let (b, nyf) = (f64::from(nb), f64::from(ny - 1));
            let min = Vec3::new(-b * d0, edge * d0, -b * d0);
            let max = Vec3::new(
                f64::from(nx + nb) * d0,
                (nyf - edge) * d0,
                f64::from(nzc + nb) * d0,
            );
            let domain = Aabb {
                min: self.offset_sph + min,
                max: self.offset_sph + max,
            };
            let bc = [BcType::None, BcType::Periodic, BcType::None];
            self.domain = Some((domain, bc));
        }

        let thickness = f64::from(nb - 1) * d0;
        let mut body = Wavemaker {
            kind: tank.kind,
            size: Vec3::new(thickness, size.y, size.z),
            pos: tank.pos + Vec3::new(-size.x / 2. - thickness / 2. - d0, 0., size.z / 2.),
            motor: Frame::IDENTITY,
        };
        match tank.kind {
            WavemakerType::Piston => {
                // Q_ROTATE_Z_TO_X.
                let q = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
                body.motor = Frame::new(body.pos, q);
            }
            WavemakerType::Flap => {
                // Q_ROTATE_Z_TO_Y, at the bottom of the tank; the box reaches below the hinge.
                let q = Quat::from_axis_angle(Vec3::X, -FRAC_PI_2);
                body.motor = Frame::new(body.pos - Vec3::new(0., 0., size.z / 2.), q);
                body.pos.z -= thickness / 2.;
                body.size.z += thickness;
            }
        }
        self.wavemaker = Some(Actuated {
            body,
            law: actuation,
        });
        let (s, b) = (self.sph.len(), self.bce.len());
        self.say(format_args!(
            "Construct wave tank\n  Particle grid size:        {nx} {ny} {nzf}\n  \
             Num. SPH particles:        {s} ({num_sph})\n  \
             Num. boundary BCE markers: {b} ({num_bce})\n  Body initialized at:   {}\n",
            vector(body.pos)
        ));
        Ok(body)
    }

    pub(super) fn wave_tank_from_description(&mut self, tank: &Description) -> Result<(), Error> {
        let table = match &tank.profile {
            Some(points) => Some(
                Interpolator::new(points.iter().map(|p| (p[0], p[1])).collect(), false)
                    .ok_or(Error::InvalidInput)?,
            ),
            None => None,
        };
        let profile = table.as_ref().map(|t| move |x: f64| t.value_slope(x).0);
        let law = Delayed {
            delay: tank.actuation_delay,
            law: tank.actuation.clone(),
        };
        let tank = WaveTank {
            kind: tank.kind,
            pos: tank.origin,
            size: tank.dimensions,
            depth: tank.depth,
            periodic: false,
            end_wall: tank.end_wall,
            profile: profile.as_ref().map(|f| f as &dyn Fn(f64) -> f64),
        };
        self.construct_wave_tank(&tank, Rc::new(law)).map(|_| ())
    }

    /// The wave maker of [Self::construct_wave_tank].
    pub fn wavemaker(&self) -> Option<Wavemaker> {
        self.wavemaker.as_ref().map(|w| w.body)
    }

    /// `ChFsiProblemWavetank::Initialize`: the wave maker of [Self::construct_wave_tank] joins `system`
    /// ([Wavemaker::install]) and the FSI bodies of the problem, as the last of `bodies`. Returns its
    /// body index and its motor, or None without a wave maker. On error nothing changes.
    pub fn add_wavemaker(
        &mut self,
        system: &mut System,
        ground: usize,
        bodies: &mut Vec<RigidBody>,
    ) -> Result<Option<(usize, FunctionMotor)>, Error> {
        let Some(Actuated { body, law }) = self.wavemaker.clone() else {
            return Ok(None);
        };
        let (id, motor) = body
            .install(system, ground, law)
            .ok_or(Error::InvalidInput)?;
        self.name_body(bodies.len(), body.name());
        bodies.push(RigidBody {
            id,
            shapes: vec![Shape::Box {
                center: Vec3::ZERO,
                rot: Quat::IDENTITY,
                dims: body.size,
            }],
            check_embedded: true,
        });
        Ok(Some((id, motor)))
    }

    // The `side` marker layers beyond both lateral faces at the downstream index `ix`.
    fn side_walls(&mut self, ix: i32, side: i32, ny: i32, z: std::ops::Range<i32>) {
        for iy in -side..0 {
            for iz in z.clone() {
                self.bce.insert([ix, iy, iz]);
                self.bce.insert([ix, ny - 1 - iy, iz]);
            }
        }
    }
}
