//! M113 brake differential steering with shaft brakes. Chrono's linear
//! solver decides the three clutch states once per step. Slipping clutches
//! supply loads and sticking clutches add compliant bilateral rows.
use super::{M113TrackPair, ShoeLoad, Vec3};
use crate::{driveline::track::brake_inputs, shaft::ClutchControl};

/// Input driveshaft torque (N·m), signed steering in `[-1,1]`, service
/// braking in `[0,1]` and the differential locking clutch command.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct M113BdsControls {
    pub torque: f64,
    pub steering: f64,
    pub braking: f64,
    pub lock: bool,
}

/// Each clutch reports the input modulation after saturation, the decision
/// made before integration and the signed torque on its first shaft (N·m).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct M113Clutch {
    pub modulation: f64,
    /// A fully released clutch also counts as slipping after the first step.
    pub slipping: bool,
    pub reaction: f64,
}

/// M113 brake differential steering (BDS). Shaft angles in radians, speeds
/// in rad/s and world +Y torques in N·m.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct M113Bds {
    pub drive_angle: f64,
    pub drive_speed: f64,
    pub box_angle: f64,
    pub box_speed: f64,
    /// Angled gearbox reaction on the chassis about Y.
    pub gearbox_torque: f64,
    /// ChTrackDrivelineBDS::GetSprocketTorque, excluding the clutches.
    /// Zero after [M113TrackPair::disconnect_bds]. After
    /// [M113TrackPair::disconnect_bds_compiled] this retains the last reading;
    /// [M113TrackPair::transmitted_torques] gives the applied component.
    pub sprocket_torques: [f64; 2],
    /// First shaft is the left axle, positive about -Y.
    pub lock: M113Clutch,
    /// First shaft is connected to chassis +Y, second to the gear's -Y.
    pub brakes: [M113Clutch; 2],
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Bds {
    pub state: M113Bds,
    clutches: [ClutchControl; 3],
    disconnected: bool,
    compiled_disconnect: bool,
    // The two axle angles are measured from zero at assembly and use
    // the opposite sign to the gears. Both brake shafts follow pitch.
    axles: [f64; 2],
}

pub(super) enum Actuation<'a> {
    Direct(f64),
    Shafts(&'a mut Bds),
}

impl M113TrackPair {
    /// Attach the shaft driveline at assembly, before the first step.
    /// The driveshaft and differential box start at rest even if the
    /// sprockets are already moving. Use `step_bds` for the resulting rig.
    pub fn with_bds(mut self) -> Option<Self> {
        if self.bds.is_some() || self.tracks[0].state.time != 0. {
            return None;
        }
        self.bds = Some(Bds::default());
        Some(self)
    }

    pub fn bds(&self) -> Option<&M113Bds> {
        self.bds.as_ref().map(|b| &b.state)
    }

    /// `ChTrackDrivelineBDS::Disconnect`: disable the planetary constraint and
    /// the locking clutch permanently and remove the driveshaft load. The
    /// driveshaft and differential box continue to spin. The brakes remain
    /// active. Later torque and lock commands have no effect. A second call
    /// changes nothing. Returns false if this rig does not have brake
    /// differential steering.
    pub fn disconnect_bds(&mut self) -> bool {
        self.disconnect(false)
    }

    /// [Self::disconnect_bds] as the C++ did before #989: only the planetary is
    /// disabled. The driveshaft torque and the lock command still act, and
    /// [M113Bds::sprocket_torques] keeps the last reading.
    pub fn disconnect_bds_compiled(&mut self) -> bool {
        self.disconnect(true)
    }

    fn disconnect(&mut self, compiled: bool) -> bool {
        let Some(bds) = &mut self.bds else {
            return false;
        };
        if !bds.disconnected {
            bds.disconnected = true;
            bds.compiled_disconnect = compiled;
            if !compiled {
                bds.state.sprocket_torques = [0.; 2];
                bds.clutches[0] = ClutchControl::default();
                bds.state.lock.slipping = true;
                bds.state.lock.reaction = 0.;
            }
        }
        true
    }

    pub fn bds_disconnected(&self) -> bool {
        self.bds.is_some_and(|bds| bds.disconnected)
    }

    /// Differential torques on the sprockets in N·m, excluding both brakes
    /// and the cross-axle clutch. Zero after disconnect, even when the last
    /// reaction was nonzero.
    pub fn transmitted_torques(&self) -> Option<[f64; 2]> {
        let bds = self.bds.as_ref()?;
        Some(if bds.disconnected {
            [0.; 2]
        } else {
            bds.state.sprocket_torques
        })
    }

    /// Advance both tracks and their coupled shafts in one direct solve.
    /// Positive steering increases the left brake, negative the right.
    /// A locked clutch can transmit more than its limit for two consecutive
    /// steps before slipping. Failure preserves the clutch history as well.
    pub fn step_bds(
        &mut self,
        dt: f64,
        controls: M113BdsControls,
        gravity: Vec3,
        loads: Option<[&[ShoeLoad]; 2]>,
    ) -> Option<&M113Bds> {
        if self.engine.is_some() {
            return None;
        }
        self.advance_bds(dt, controls, gravity, loads)
    }

    pub(super) fn advance_bds(
        &mut self,
        dt: f64,
        controls: M113BdsControls,
        gravity: Vec3,
        loads: Option<[&[ShoeLoad]; 2]>,
    ) -> Option<&M113Bds> {
        let mut bds = self.bds?;
        bds.prepare(dt, controls, self)?;
        self.integrate(
            dt,
            [0.; 2],
            gravity,
            loads.map_or([None; 2], |l| l.map(Some)),
            Actuation::Shafts(&mut bds),
        )?;
        self.bds = Some(bds);
        self.bds()
    }
}

// Rows on chassis pitch, left gear, right gear, driveshaft and box.
// The brake shafts follow chassis +Y. The sprocket shafts follow gear -Y.
// This difference in shaft signs is part of ChTrackBrakeShafts::Construct.
const CLUTCHES: [[f64; 5]; 3] = [
    [0., -1., 1., 0., 0.],
    [1., 1., 0., 0., 0.],
    [1., 0., 1., 0., 0.],
];

pub(super) struct ShaftRow {
    pub coefficients: [f64; 5],
    pub target: f64,
    pub compliance: f64,
}

impl Bds {
    // Keep a unit diagonal in inactive slots so row numbers stay constant.
    const INACTIVE: ShaftRow = ShaftRow {
        coefficients: [0.; 5],
        target: 0.,
        compliance: 1.,
    };

    fn prepare(&mut self, dt: f64, command: M113BdsControls, pair: &M113TrackPair) -> Option<()> {
        let [l, r] = brake_inputs(command.steering, command.braking)?;
        if !command.torque.is_finite() {
            return None;
        }
        // A disconnected driveline takes no torque and its lock stays disabled.
        let released = self.disconnected && !self.compiled_disconnect;
        let torque = if released { 0. } else { command.torque };
        let state = &mut self.state;
        state.drive_speed += torque * dt / 0.5;
        state.lock.modulation = f64::from(command.lock);
        state.brakes[0].modulation = l;
        state.brakes[1].modulation = r;
        let [a, b] = pair.tracks().map(|t| t.shaft_speed);
        let c = pair.chassis();
        let slips = [a - b, c.speed - a, c.speed - b];
        let limits = [100. * state.lock.modulation, 10000. * l, 10000. * r];
        let angles = self.relative(c.pitch);
        for (i, ctrl) in self.clutches.iter_mut().enumerate() {
            if i == 0 && released {
                continue;
            }
            let limit = limits[i];
            ctrl.decide([-limit, limit], angles[i], slips[i]);
            if ctrl.lock.is_none() {
                ctrl.reaction = if ctrl.direction > 0 { -limit } else { limit };
            }
        }
        Some(())
    }

    fn relative(&self, pitch: f64) -> [f64; 3] {
        let [a, b] = self.axles;
        [a - b, pitch - a, pitch - b]
    }

    pub fn slip_loads(&self) -> [f64; 3] {
        let mut loads = [0.; 3];
        for (clutch, coefficients) in self.clutches.iter().zip(CLUTCHES) {
            if clutch.lock.is_none() {
                for (load, c) in loads.iter_mut().zip(coefficients) {
                    *load += clutch.reaction * c;
                }
            }
        }
        loads
    }

    pub fn rows(&self, dt: f64, pitch: f64) -> [ShaftRow; 5] {
        let relative = self.relative(pitch);
        let target = |gap: f64| (-gap / dt).clamp(-0.6, 0.6);
        std::array::from_fn(|i| match i {
            // ChShaftsGearboxAngled transfers a torque to the chassis.
            // The planar guide absorbs the longitudinal component.
            0 => ShaftRow {
                coefficients: [-1., 0., 0., -0.5, -1.],
                target: 0.,
                compliance: 0.,
            },
            // Planetary with ordinary ratio -1 and phase drift correction.
            1 if self.disconnected => Self::INACTIVE,
            1 => ShaftRow {
                coefficients: [0., 1., 1., 0., 2.],
                target: target(2. * self.state.box_angle - self.axles[0] - self.axles[1]),
                compliance: 0.,
            },
            _ => {
                let j = i - 2;
                if let Some(held) = self.clutches[j].lock {
                    ShaftRow {
                        coefficients: CLUTCHES[j],
                        target: target(relative[j] - held),
                        // Both original shafts have inertia 0.4. Use
                        // their inverse sum before eliminating couplings.
                        compliance: 1e-8 * (1. / 0.4 + 1. / 0.4),
                    }
                } else {
                    Self::INACTIVE
                }
            }
        })
    }

    pub fn finish(&mut self, dt: f64, speeds: [f64; 4], impulses: &[f64]) -> Option<()> {
        let [a, b, drive, carrier] = speeds;
        self.axles[0] -= a * dt;
        self.axles[1] -= b * dt;
        let s = &mut self.state;
        s.drive_speed = drive;
        s.box_speed = carrier;
        s.drive_angle += drive * dt;
        s.box_angle += carrier * dt;
        s.gearbox_torque = -impulses[0] / dt;
        // ChShaftsPlanetary skips IntFromDescriptor while disabled,
        // preserving the previously reported multiplier.
        if !self.disconnected {
            s.sprocket_torques = [impulses[1] / dt; 2];
        }
        let [left, right] = &mut s.brakes;
        for (i, out) in [&mut s.lock, left, right].into_iter().enumerate() {
            let ctrl = &mut self.clutches[i];
            out.slipping = ctrl.lock.is_none();
            if !out.slipping {
                ctrl.reaction = impulses[2 + i] / dt;
            }
            out.reaction = ctrl.reaction;
            if !out.reaction.is_finite() {
                return None;
            }
        }
        [
            s.gearbox_torque,
            s.sprocket_torques[0],
            s.box_angle,
            s.drive_angle,
            self.axles[0],
            self.axles[1],
        ]
        .into_iter()
        .all(f64::is_finite)
        .then_some(())
    }
}
