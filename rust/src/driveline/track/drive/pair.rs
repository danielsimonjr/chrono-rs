//! Left and right M113 chains linked through two revolute bearings to one
//! chassis. Chassis coordinates are the center of mass and pitch about +Y.
//! The planar guide absorbs lateral loads and roll/yaw moments.
use super::{
    super::components::{CHASSIS_COM, CHASSIS_MASS, CHASSIS_MOMENTS},
    Cholesky, M113Track, Quat, ShoeLoad, TrackBelt, TrackState, Vec3, GEAR_INERTIA, GEAR_MASS,
};

mod bds;
use bds::{Actuation, Bds};
pub use bds::{M113Bds, M113BdsControls, M113Clutch};
mod powered;
pub use powered::{M113Driver, M113Powertrain};
mod dynamics;
mod wheels;
pub use dynamics::M113Carrier;
use dynamics::Suspension;
use wheels::Wheels;
pub use wheels::{M113Wheel, M113WheelMounts};

/// World positions (m), pitch (rad) and their time derivatives. Sprocket
/// centers and velocities are in left, right order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M113Chassis {
    pub position: Vec3,
    pub velocity: Vec3,
    pub pitch: f64,
    pub speed: f64,
    pub gear_positions: [Vec3; 2],
    pub gear_velocities: [Vec3; 2],
}

/// Transmission output and driver commands for M113 simple drive and brakes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct M113Controls {
    /// Driveshaft torque in N·m. Positive drives both gears about +Y.
    pub torque: f64,
    /// Signed steering in `[-1, 1]`. Positive reduces left sprocket torque.
    pub steering: f64,
    /// Service brake fraction in `[0, 1]` on both sides.
    pub braking: f64,
    /// Allow the inside gear torque to reverse beyond half steering.
    pub gyration: bool,
}

/// Loads and speeds at synchronization, before integrating the step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M113Drive {
    /// Signed mean axle shaft speed in rad/s (negative for forward rotation).
    pub speed: f64,
    /// Left and right driving torques about +Y on the sprockets, in N·m.
    pub sprocket_torques: [f64; 2],
    /// Brake torques on the chassis about +Y, opposite those on the gears.
    pub brake_torques: [f64; 2],
}

/// Both single-pin chains and independent shafts. The chassis and gears
/// translate, and pitch changes the bearing velocities. Optional freely
/// spinning wheels on fixed mounts or moving carriers support the upper pads.
/// All paired inputs are ordered left then right.
#[derive(Clone, Debug)]
pub struct M113TrackPair {
    tracks: [M113Track; 2],
    chassis: M113Chassis,
    wheels: Option<Box<Wheels>>,
    suspension: Option<Box<Suspension>>,
    bds: Option<Bds>,
    engine: Option<(crate::powertrain::ConfiguredPowertrain, M113Powertrain)>,
}

impl M113TrackPair {
    /// Stationary chassis and chains with initial gear angles and speeds about +Y.
    pub fn new(angles: [f64; 2], speeds: [f64; 2]) -> Option<Self> {
        let tracks = [
            M113Track::new(true, angles[0], speeds[0])?,
            M113Track::new(false, angles[1], speeds[1])?,
        ];
        let chassis = M113Chassis {
            position: CHASSIS_COM,
            velocity: Vec3::ZERO,
            pitch: 0.,
            speed: 0.,
            gear_positions: [tracks[0].mount, tracks[1].mount],
            gear_velocities: [Vec3::ZERO; 2],
        };
        Some(Self {
            tracks,
            chassis,
            wheels: None,
            suspension: None,
            bds: None,
            engine: None,
        })
    }

    /// Assemble five spinning road wheels and one idler per side. Arms
    /// and carriers are held at prescribed offsets, with no additional
    /// mass. Each band samples the upper shoe pad at its center plane.
    /// Require |arm angle| < π and |idler position| < 0.5 m.
    pub fn with_wheels(
        angles: [f64; 2],
        speeds: [f64; 2],
        mounts: [M113WheelMounts; 2],
    ) -> Option<Self> {
        let mut pair = Self::new(angles, speeds)?;
        pair.wheels = Some(Box::new(wheels::assemble(&wheels::parts(mounts)?)?));
        Some(pair)
    }

    /// Start at nominal arm and idler travel. Ten torsion springs, six
    /// shocks and two prismatic idler tensioners couple the 12 rotating
    /// wheels to the planar chassis. Uses rigid joints without bushings.
    pub fn suspended(angles: [f64; 2], speeds: [f64; 2]) -> Option<Self> {
        let mut pair = Self::new(angles, speeds)?;
        let parts = wheels::parts([M113WheelMounts::default(); 2])?;
        pair.wheels = Some(Box::new(wheels::assemble(&parts)?));
        pair.suspension = Some(Box::new(Suspension::new(&parts)));
        Some(pair)
    }

    /// Five moving trailing arms, then the idler carrier, for each side.
    pub fn carriers(&self) -> Option<&[[M113Carrier; 6]; 2]> {
        self.suspension.as_deref().map(|s| &s.carriers)
    }

    /// Five road wheels front to rear, then the idler, for each side.
    pub fn wheels(&self) -> Option<&[[M113Wheel; 6]; 2]> {
        self.wheels.as_deref()
    }

    pub fn chassis(&self) -> &M113Chassis {
        &self.chassis
    }

    pub fn tracks(&self) -> [&TrackState; 2] {
        [&self.tracks[0].state, &self.tracks[1].state]
    }

    /// Sample one belt for side 0 (left) or 1 (right), in the current pose.
    pub fn belt_loads(&self, side: usize, dt: f64, belt: TrackBelt) -> Option<Vec<ShoeLoad>> {
        self.tracks.get(side)?.belt_loads(dt, belt)
    }

    /// Advance without external shoe loads. Gravity acts on all masses.
    pub fn step(&mut self, dt: f64, shafts: [f64; 2], gravity: Vec3) -> Option<&M113Chassis> {
        self.integrate(dt, shafts, gravity, [None, None], Actuation::Direct(0.))
    }

    /// Advance with two shaft torques about -Y, gravity and per-shoe terrain
    /// loads. Failure leaves both chains and the chassis unchanged.
    pub fn step_loaded(
        &mut self,
        dt: f64,
        shafts: [f64; 2],
        gravity: Vec3,
        loads: [&[ShoeLoad]; 2],
    ) -> Option<&M113Chassis> {
        self.integrate(dt, shafts, gravity, loads.map(Some), Actuation::Direct(0.))
    }

    /// Synchronize the M113 simple driveline and rotational brakes, then
    /// advance both chains with optional terrain loads. The M113 has unit
    /// differential bias. Brakes act between chassis and gear even when
    /// the drive torque vanishes. Like ChLinkLockBrake::UpdateForces, this
    /// applies a signed torque without enforcing a sticking constraint.
    /// The planar guide absorbs the yaw moment from differential steering.
    pub fn step_driven(
        &mut self,
        dt: f64,
        controls: M113Controls,
        gravity: Vec3,
        loads: Option<[&[ShoeLoad]; 2]>,
    ) -> Option<M113Drive> {
        if !(0.0..=1.0).contains(&controls.braking) {
            return None;
        }
        let [speed, left, right] = super::super::simple_split(
            self.tracks().map(|t| t.shaft_speed),
            controls.torque,
            controls.steering,
            1.,
            controls.gyration,
        )?;
        let sprocket_torques = [left, right];
        // Hub marker Z is world -Y. Chrono flips the marker torque on the
        // chassis only for strictly positive relative angular velocity.
        let limit = 10_000. * controls.braking;
        let brake_torques = self.tracks().map(|t| {
            if t.speed > self.chassis.speed {
                limit
            } else {
                -limit
            }
        });
        let shafts = [0, 1].map(|k| brake_torques[k] - sprocket_torques[k]);
        self.integrate(
            dt,
            shafts,
            gravity,
            loads.map_or([None; 2], |l| l.map(Some)),
            Actuation::Direct(brake_torques[0] + brake_torques[1]),
        )?;
        Some(M113Drive {
            speed,
            sprocket_torques,
            brake_torques,
        })
    }

    fn integrate(
        &mut self,
        dt: f64,
        shafts: [f64; 2],
        gravity: Vec3,
        loads: [Option<&[ShoeLoad]>; 2],
        actuation: Actuation<'_>,
    ) -> Option<&M113Chassis> {
        if self.bds.is_some() != matches!(actuation, Actuation::Shafts(_)) {
            return None;
        }
        let mut chassis = self.chassis;
        let mut wheels = self.wheels.clone();
        let mut advance = |k: usize| {
            let combined;
            let loads = if let Some(w) = &mut wheels {
                combined = wheels::shoe_loads(&mut w[k], &self.tracks[k], loads[k], dt)?;
                Some(combined.as_slice())
            } else {
                loads[k]
            };
            self.tracks[k].advance(dt, shafts[k], gravity, loads, chassis.gear_velocities[k])
        };
        let mut states = [advance(0)?, advance(1)?];
        let mut suspension = self.suspension.clone();
        chassis.solve_bearings(
            dt,
            gravity,
            actuation,
            &mut states,
            wheels.as_deref_mut(),
            suspension.as_deref_mut(),
        )?;
        self.suspension = suspension;
        self.wheels = wheels;
        for (k, (track, state)) in self.tracks.iter_mut().zip(states).enumerate() {
            track.mount = chassis.gear_positions[k];
            track.state = state;
        }
        self.chassis = chassis;
        Some(&self.chassis)
    }
}

impl M113Chassis {
    fn solve_bearings(
        &mut self,
        dt: f64,
        gravity: Vec3,
        actuation: Actuation<'_>,
        states: &mut [TrackState; 2],
        wheels: Option<&mut Wheels>,
        suspension: Option<&mut Suspension>,
    ) -> Option<()> {
        // Gears and free rollers share the same revolute bearing equations.
        // Each rotor already includes its unconstrained spin increment.
        let mut rotors = Vec::with_capacity(if wheels.is_some() { 14 } else { 2 });
        for (k, gear) in states.iter().enumerate() {
            let position = self.gear_positions[k];
            rotors.push(M113Wheel {
                mount: Vec3::Y * position.y,
                position,
                velocity: self.gear_velocities[k],
                mass: GEAR_MASS,
                inertia: GEAR_INERTIA,
                angle: gear.angle,
                speed: gear.speed,
                contact_force: gear.gear_force,
                ..M113Wheel::default()
            });
        }
        if let Some(w) = wheels.as_deref() {
            rotors.extend_from_slice(w.as_flattened());
        }
        dynamics::project(dt, gravity, actuation, self, &mut rotors, suspension)?;
        for (k, gear) in states.iter_mut().enumerate() {
            let rotor = rotors[k];
            self.gear_positions[k] = rotor.position;
            self.gear_velocities[k] = rotor.velocity;
            gear.angle = rotor.angle;
            gear.speed = rotor.speed;
            gear.shaft_speed = -rotor.speed;
            gear.chassis_force = rotor.chassis_force;
        }
        if let Some(w) = wheels {
            w.as_flattened_mut().copy_from_slice(&rotors[2..]);
        }
        Some(())
    }
}
