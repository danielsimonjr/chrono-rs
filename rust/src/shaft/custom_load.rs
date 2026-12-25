//! ChShaftsLoad: a torque between two shafts from a law that the user writes, and the counts of the shaft couplings.

use super::Shaft;

/// The difference step of `ChLoadCustomMultiple::ComputeJacobian`.
const DELTA: f64 = 1e-8;

/// The law of a [ShaftsLoad].
pub trait ShaftShaftTorque {
    /// `ComputeShaftShaftTorque`: the torque on shaft 1 (N·m) at the rotation and the speed of shaft 1 relative to shaft
    /// 2 (rad, rad/s). Shaft 2 takes the opposite. `ChShaftsLoads.h` documents the other shaft; `ChShaftsLoad::ComputeQ`
    /// and its two compiled laws use this sign.
    fn compute_shaft_shaft_torque(&self, rel_rot: f64, rel_rot_dt: f64) -> f64;
}

impl<F: Fn(f64, f64) -> f64> ShaftShaftTorque for F {
    fn compute_shaft_shaft_torque(&self, rel_rot: f64, rel_rot_dt: f64) -> f64 {
        self(rel_rot, rel_rot_dt)
    }
}

/// The load of a law at one state of the shafts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShaftsLoad {
    /// `GetTorque`.
    pub torque: f64,
    /// The generalized load on shaft 1 and shaft 2.
    pub q: [f64; 2],
    /// K = −∂Q/∂(angles) and R = −∂Q/∂(speeds), by rows.
    pub stiffness: [[f64; 2]; 2],
    pub damping: [[f64; 2]; 2],
}

impl ShaftsLoad {
    /// The relative rotations and speeds at which [Self::from_torques] needs the law: the state, then each angle and each
    /// speed moved by the difference step.
    pub fn points(shafts: &[Shaft; 2]) -> Option<[[f64; 2]; 5]> {
        let [s1, s2] = shafts;
        if !s1.valid() || !s2.valid() {
            return None;
        }
        let ([x1, x2], [v1, v2]) = ([s1.angle, s2.angle], [s1.speed, s2.speed]);
        let points = [
            [x1 - x2, v1 - v2],
            [x1 + DELTA - x2, v1 - v2],
            [x1 - (x2 + DELTA), v1 - v2],
            [x1 - x2, v1 + DELTA - v2],
            [x1 - x2, v1 - (v2 + DELTA)],
        ];
        points
            .iter()
            .flatten()
            .all(|v| v.is_finite())
            .then_some(points)
    }

    /// The load from the torques of the law at [Self::points]. With `compiled_quirks` the torque and the load are those of
    /// the last difference, with the speed of shaft 2 moved, as `ChLoadBase::Update` leaves them. None for a result that
    /// is not finite.
    pub fn from_torques(torques: [f64; 5], compiled_quirks: bool) -> Option<Self> {
        let torque = torques[if compiled_quirks { 4 } else { 0 }];
        // The rows of shaft 1 and shaft 2 in the column of one moved coordinate.
        let slope = |i: usize, sign: f64| (sign * torques[i] - sign * torques[0]) * (-1. / DELTA);
        let matrix = |i: usize| [1., -1.].map(|sign| [slope(i, sign), slope(i + 1, sign)]);
        let load = Self {
            torque,
            q: [torque, -torque],
            stiffness: matrix(1),
            damping: matrix(3),
        };
        let all = load.stiffness.iter().chain(&load.damping).flatten();
        let ok = torques.iter().chain(all).all(|v| v.is_finite());
        ok.then_some(load)
    }

    /// `Update` of a stiff load with the `law` at the state of the shafts; see [Self::from_torques].
    pub fn update(
        law: &impl ShaftShaftTorque,
        shafts: &[Shaft; 2],
        compiled_quirks: bool,
    ) -> Option<Self> {
        let torques =
            Self::points(shafts)?.map(|[rot, rate]| law.compute_shaft_shaft_torque(rot, rate));
        Self::from_torques(torques, compiled_quirks)
    }
}

/// A coupling between shafts, for the sizes that its class reports to the solver.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShaftCoupling {
    Gearbox,
    GearboxAngled,
    Planetary,
    MotorPosition,
    MotorSpeed,
    TorqueConverter,
}

impl ShaftCoupling {
    /// All couplings; the index is the code of the Wasm interface.
    pub const ALL: [Self; 6] = [
        Self::Gearbox,
        Self::GearboxAngled,
        Self::Planetary,
        Self::MotorPosition,
        Self::MotorSpeed,
        Self::TorqueConverter,
    ];

    /// `GetNumAffectedCoords`: the coordinates of the shafts and of the housing of a gearbox; None for the torque
    /// converter, whose class has no such count.
    pub fn num_affected_coords(self) -> Option<usize> {
        match self {
            Self::Gearbox | Self::GearboxAngled => Some(6 + 2 * Shaft::COORDINATES),
            Self::Planetary => Some(3 * Shaft::COORDINATES),
            Self::MotorPosition | Self::MotorSpeed => Some(2 * Shaft::COORDINATES),
            Self::TorqueConverter => None,
        }
    }

    /// `GetNumConstraintsBilateral`: a torque converter applies torques and has no row.
    pub fn num_constraints_bilateral(self) -> usize {
        usize::from(self != Self::TorqueConverter)
    }

    /// `GetNumCoordsPosLevel`: the variable in which a speed motor integrates its speed.
    pub fn num_coords_pos_level(self) -> usize {
        usize::from(self == Self::MotorSpeed)
    }
}
