//! Pitman arm steering driven through a steering column of shafts, following ChPitmanArmShafts.
use super::{Frame, PitmanSpec, System};
use crate::{
    coupled::{Coupling, Couplings},
    shaft::{checkpoint::Train, Link, MotorFunction, MotorMode, Shaft},
};

/// Column between the steering wheel and the Pitman arm. A motor turns shaft C1 against the fixed shaft C, the column joins
/// C1 to A1, a reduction gear joins A1 to A, and A turns with the arm.
///
/// Shaft C is fixed in the world, as in Chrono. The column thus holds the absolute angle of the arm: use it on a chassis
/// that does not turn about the axis of the arm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColumnSpec {
    /// Turns of the column per turn of the arm.
    pub ratio: f64,
    /// Inertia of each of the four shafts in kg m^2.
    pub inertia: f64,
    /// Torsional stiffness of the column in N m/rad, or None for a rigid column.
    pub stiffness: Option<f64>,
}

/// Handles of an installed Pitman arm with a steering column.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PitmanColumn {
    /// Steering link body to which the tie rods attach.
    pub link: usize,
    pub arm: usize,
    pub hinge: usize,
    pub universal: usize,
    pub idler: usize,
    /// Shafts C (fixed), C1, A1 and A.
    pub shafts: [usize; 4],
    /// Shaft links: the motor, the reduction gear, and the rigid gear or the spring of the column.
    pub motor: usize,
    pub gear: usize,
    pub column: usize,
    /// Coupling of shaft A to the arm body.
    pub coupling: usize,
    /// Motor angle at full lock in radians.
    pub full_lock: f64,
}

impl ColumnSpec {
    /// Install a Pitman arm at a chassis-local mount with this column in place of its motor. `arm.max_angle` is the angle of
    /// the arm at full lock. All three systems remain unchanged on failure. Advance them with [Couplings::step].
    pub fn install(
        self,
        arm: &PitmanSpec,
        (world, train, couplings): (&mut System, &mut Train, &mut Couplings),
        chassis: usize,
        frame: Frame,
    ) -> Option<PitmanColumn> {
        if !(self.inertia > 0. && self.inertia.is_finite()) {
            return None;
        }
        let (mut trial, mut line, mut links) = (world.clone(), train.clone(), couplings.clone());
        let parts = arm.linkage(&mut trial, chassis, frame)?;
        let first = trial.joints.len();
        trial
            .joints
            .extend([parts.hinge, parts.universal, parts.idler]);
        let c = line.shafts.len();
        let shafts = [c, c + 1, c + 2, c + 3];
        line.shafts.extend(shafts.map(|id| Shaft {
            inertia: self.inertia,
            angle: 0.,
            speed: 0.,
            torque: 0.,
            fixed: id == c,
        }));
        let [c, c1, a1, a] = shafts;
        // The motor holds the angle of C minus C1. Positive steering turns the arm by a negative angle about its axis.
        let law = MotorFunction::Setpoint {
            value: 0.,
            last: 0.,
            dt: 0.,
        };
        let motor = line.add_driven_motor(c, c1, MotorMode::Position, law)?;
        let gear = line.add_phased_gear(a, a1, self.ratio)?;
        let column = match self.stiffness {
            None => line.add_phased_gear(a1, c1, 1.)?,
            Some(stiffness) => {
                let spring = Link::TorsionLoad {
                    a: c1,
                    b: a1,
                    stiffness,
                    damping: 0.,
                };
                spring.torsion_state(&line.shafts)?;
                line.links.push(spring);
                line.links.len() - 1
            }
        };
        // The axis of a coupling is in the axes of the body. Chrono gives it the axis in world coordinates.
        let axis = trial
            .body(parts.arm)?
            .orientation
            .conjugate()
            .rotate(parts.axis);
        let rotation = Coupling::Rotation {
            shaft: a,
            body: parts.arm,
            axis,
        };
        let coupling = links.add(rotation, &trial, &line)?;
        let full_lock = self.ratio * arm.max_angle;
        if !full_lock.is_finite() {
            return None;
        }
        (*world, *train, *couplings) = (trial, line, links);
        Some(PitmanColumn {
            link: parts.link,
            arm: parts.arm,
            hinge: first,
            universal: first + 1,
            idler: first + 2,
            shafts,
            motor,
            gear,
            column,
            coupling,
            full_lock,
        })
    }
}

impl PitmanColumn {
    /// Set normalized steering in [-1, 1] for the next step.
    pub fn set_steering(&self, train: &mut Train, input: f64) -> bool {
        (-1.0..=1.).contains(&input) && train.set_motor_setpoint(self.motor, self.full_lock * input)
    }
}
