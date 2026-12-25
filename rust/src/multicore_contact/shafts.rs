// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The `ChShaft` elements of a multicore system and the items that join
//! them: one velocity column per shaft after the six of every body, then
//! one per motor with one variable, then the three of every particle
//! (`num_dof` of `ChSystemMulticore::Setup`, ChSystemMulticore.cpp:542).
//!
//! `UpdateOtherPhysics` injects the rows of the items that
//! `GetBilateralType` knows (ChSystemMulticore.cpp:461-482) after the rows
//! of the links: `ChShaftsCouple` with one row (SHAFT_SHAFT, here
//! `ChShaftsGear`), `ChShaftsPlanetary` (SHAFT_SHAFT_SHAFT),
//! `ChShaftsGearbox` and `ChShaftsGearboxAngled` (SHAFT_SHAFT_BODY) and
//! `ChShaftBodyRotation` (SHAFT_BODY); `ChConstraintBilateral::Build_D`
//! writes their columns in ascending order. Every item has a zero
//! right-hand side (`ConstraintsBiLoad_C` with no residual) and zero
//! compliance. `ChShaftBodyTranslation` has no type there (`UNKNOWN`), so
//! the compiled system never injects its row and the shaft and the body
//! move as if the item were absent. The row is injected here as
//! `ChShaftBodyTranslation::InjectConstraints` does it in the other
//! systems, and dropped with `compiled_quirks`.
//!
//! Items that apply torques and add no row are [`ShaftLoad`]s.
//!
//! A motor with one variable (`ChLinkMotorRotationSpeed`,
//! `ChLinkMotorLinearSpeed`, `ChSystemMulticore::AddLink`) has a column of
//! unit mass whose force is the imposed speed times the step
//! (`VariablesFbLoadForces`); no row reaches the column, so after the step
//! it holds the speed integrated over time (`aux_dt`). The rows of the
//! motor link itself are `ChConstraintTwoBodies` rows of the link list
//! ([`super::constraints::BilateralRow`]).
//!
//! Angles in rad, speeds in rad/s, torques in N·m, inertias in kg·m².

use super::constraints::ShaftRow;
use super::loads::ShaftLoad;
use crate::math::{Quat, Vec3};
pub use crate::shaft::Shaft;

/// Largest number of shafts of one system.
pub const MAX_SHAFTS: usize = 4096;
/// Largest number of shaft items of one system.
pub const MAX_SHAFT_LINKS: usize = 4096;
/// Largest number of shaft loads of one system.
pub const MAX_SHAFT_LOADS: usize = 4096;
/// Largest number of curve points in all shaft loads of one system.
pub const MAX_CURVE_POINTS: usize = 65536;
/// Largest number of motor variables of one system.
pub const MAX_MOTORS: usize = 4096;

/// One item that joins shafts, with the members of its C++ class.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShaftLink {
    /// `ChShaftsCouple` with one bilateral row: `Cq_a` on `shafts[0]` and
    /// `Cq_b` on `shafts[1]` (`ChShaftsGear`: the ratio and -1).
    Couple { shafts: [usize; 2], cq: [f64; 2] },
    /// `ChShaftsGearbox`: shafts 1 and 2 in the truss `body`, `r1`, `r2`,
    /// `r3` of `SetTransmissionRatio` and the shaft direction in the body
    /// frame as `Initialize` stores it (not normalized).
    Gearbox {
        shafts: [usize; 2],
        body: usize,
        r: [f64; 3],
        direction: Vec3,
    },
    /// `ChShaftsGearboxAngled`: the ratio `t0` and the two shaft directions
    /// in the body frame as `Initialize` stores them.
    GearboxAngled {
        shafts: [usize; 2],
        body: usize,
        ratio: f64,
        directions: [Vec3; 2],
    },
    /// `ChShaftsPlanetary`: the ratios `r1`, `r2`, `r3` of the carrier and
    /// the two wheels.
    Planetary { shafts: [usize; 3], r: [f64; 3] },
    /// `ChShaftBodyRotation`: the unit direction of the shaft in the body
    /// frame.
    BodyRotation {
        shaft: usize,
        body: usize,
        direction: Vec3,
    },
    /// `ChShaftBodyTranslation`: the unit direction of the shaft and a
    /// point on it (m), in the body frame. One radian of the shaft is one
    /// metre along the direction.
    BodyTranslation {
        shaft: usize,
        body: usize,
        direction: Vec3,
        position: Vec3,
    },
}

fn finite(v: Vec3) -> bool {
    v.is_finite()
}

// ChVector3::GetNormalized: v * (1 / |v|), the X axis below the smallest
// normal length.
fn vnorm(v: Vec3) -> Option<Vec3> {
    let length = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
    if !length.is_finite() {
        return None;
    }
    if length < f64::MIN_POSITIVE {
        return Some(Vec3::new(1., 0., 0.));
    }
    let inv = 1. / length;
    Some(Vec3::new(v.x * inv, v.y * inv, v.z * inv))
}

impl ShaftLink {
    /// `ChShaftsGear::Initialize(a, b)` with `SetTransmissionRatio(ratio)`.
    /// `None` for one shaft twice or a ratio that is not finite.
    pub fn gear(a: usize, b: usize, ratio: f64) -> Option<Self> {
        (a != b && ratio.is_finite()).then_some(Self::Couple {
            shafts: [a, b],
            cq: [ratio, -1.],
        })
    }

    /// `ChShaftsGearbox::Initialize(a, b, body, direction)` with
    /// `SetTransmissionRatio(ratio)`: r1 = ratio, r2 = -1, r3 = 1 - ratio.
    /// The direction is kept as given, as `Initialize` keeps it. `None` for
    /// one shaft twice or a value that is not finite.
    pub fn gearbox(a: usize, b: usize, body: usize, direction: Vec3, ratio: f64) -> Option<Self> {
        (a != b && ratio.is_finite() && finite(direction)).then_some(Self::Gearbox {
            shafts: [a, b],
            body,
            r: [ratio, -1., 1. - ratio],
            direction,
        })
    }

    /// `ChShaftsGearboxAngled::Initialize(a, b, body, dir_1, dir_2)` with
    /// `SetTransmissionRatio(ratio)`. `None` for one shaft twice or a value
    /// that is not finite.
    pub fn gearbox_angled(
        a: usize,
        b: usize,
        body: usize,
        directions: [Vec3; 2],
        ratio: f64,
    ) -> Option<Self> {
        let ok = a != b && ratio.is_finite() && directions.iter().all(|&d| finite(d));
        ok.then_some(Self::GearboxAngled {
            shafts: [a, b],
            body,
            ratio,
            directions,
        })
    }

    /// `ChShaftsPlanetary::Initialize(a, b, c)` with
    /// `SetTransmissionRatios(r1, r2, r3)`. `None` for a shaft twice, a
    /// ratio that is not finite or three zero ratios.
    pub fn planetary(shafts: [usize; 3], r: [f64; 3]) -> Option<Self> {
        let [a, b, c] = shafts;
        let ok = a != b
            && a != c
            && b != c
            && r.iter().all(|v| v.is_finite())
            && r.iter().any(|&v| v != 0.);
        ok.then_some(Self::Planetary { shafts, r })
    }

    /// [`Self::planetary`] with `SetTransmissionRatioOrdinary(t0)`: r1 =
    /// 1 - t0, r2 = t0, r3 = -1.
    pub fn planetary_ordinary(shafts: [usize; 3], t0: f64) -> Option<Self> {
        Self::planetary(shafts, [1. - t0, t0, -1.])
    }

    /// `ChShaftBodyRotation::Initialize(shaft, body, direction)`: the
    /// direction normalized as `Vnorm` does. `None` for a direction that
    /// is not finite.
    pub fn body_rotation(shaft: usize, body: usize, direction: Vec3) -> Option<Self> {
        Some(Self::BodyRotation {
            shaft,
            body,
            direction: vnorm(direction)?,
        })
    }

    /// `ChShaftBodyTranslation::Initialize(shaft, body, direction,
    /// position)`: the direction normalized as `Vnorm` does. `None` for a
    /// value that is not finite.
    pub fn body_translation(
        shaft: usize,
        body: usize,
        direction: Vec3,
        position: Vec3,
    ) -> Option<Self> {
        let direction = vnorm(direction)?;
        finite(position).then_some(Self::BodyTranslation {
            shaft,
            body,
            direction,
            position,
        })
    }

    /// Whether `GetBilateralType` knows the item, so that the compiled
    /// system injects its row.
    pub fn typed(&self) -> bool {
        !matches!(self, Self::BodyTranslation { .. })
    }

    /// The shafts of the item.
    pub fn shafts(&self) -> Vec<usize> {
        match *self {
            Self::Couple { shafts, .. }
            | Self::Gearbox { shafts, .. }
            | Self::GearboxAngled { shafts, .. } => shafts.to_vec(),
            Self::Planetary { shafts, .. } => shafts.to_vec(),
            Self::BodyRotation { shaft, .. } | Self::BodyTranslation { shaft, .. } => vec![shaft],
        }
    }

    /// The body of the item, if any.
    pub fn body(&self) -> Option<usize> {
        match *self {
            Self::Gearbox { body, .. }
            | Self::GearboxAngled { body, .. }
            | Self::BodyRotation { body, .. }
            | Self::BodyTranslation { body, .. } => Some(body),
            _ => None,
        }
    }

    /// The row that `LoadConstraintJacobians` leaves in the descriptor.
    /// `rotation` is the rotation of the body of the item, which only
    /// [`Self::BodyTranslation`] reads.
    pub fn row(&self, rotation: Quat) -> ShaftRow {
        match *self {
            Self::Couple { shafts, cq } => ShaftRow::ShaftShaft { shafts, cq },
            Self::Gearbox {
                shafts,
                body,
                r,
                direction: d,
            } => ShaftRow::ShaftShaftBody {
                shafts,
                body,
                cq: [r[0], r[1]],
                cq_body: [0., 0., 0., d.x * r[2], d.y * r[2], d.z * r[2]],
            },
            Self::GearboxAngled {
                shafts,
                body,
                ratio,
                directions: [d1, d2],
            } => ShaftRow::ShaftShaftBody {
                shafts,
                body,
                cq: [ratio, -1.],
                cq_body: [
                    0.,
                    0.,
                    0.,
                    ratio * d1.x - d2.x,
                    ratio * d1.y - d2.y,
                    ratio * d1.z - d2.z,
                ],
            },
            Self::Planetary { shafts, r } => ShaftRow::ShaftShaftShaft { shafts, cq: r },
            Self::BodyRotation {
                shaft,
                body,
                direction: d,
            } => ShaftRow::ShaftBody {
                shaft,
                body,
                cq_shaft: -1.,
                cq_body: [0., 0., 0., d.x, d.y, d.z],
            },
            Self::BodyTranslation {
                shaft,
                body,
                direction,
                position,
            } => {
                let m = crate::rotation::raw_quat_matrix(rotation);
                let d = direction;
                let x = |r: usize| m[r][0] * d.x + m[r][1] * d.y + m[r][2] * d.z;
                let w = position.cross(d);
                ShaftRow::ShaftBody {
                    shaft,
                    body,
                    cq_shaft: -1.,
                    cq_body: [x(0), x(1), x(2), w.x, w.y, w.z],
                }
            }
        }
    }

    /// `ConstraintsFetch_react(1 / step)` from the Lagrange multiplier of
    /// the row (N·m·s): the reaction torque of the item, N·m (negated for
    /// `ChShaftBodyRotation` and `ChShaftBodyTranslation`). `None` for a step that is not finite and
    /// positive.
    pub fn reaction(&self, multiplier: f64, step: f64) -> Option<f64> {
        if !(step.is_finite() && step > 0.) {
            return None;
        }
        let factor = 1. / step;
        Some(match self {
            Self::BodyRotation { .. } | Self::BodyTranslation { .. } => -multiplier * factor,
            _ => multiplier * factor,
        })
    }
}

/// The variable of a motor link with one state (`ChLinkMotorRotationSpeed`
/// or `ChLinkMotorLinearSpeed`): the value of its speed function at the
/// start of the next step (rad/s or m/s) and the integrated speed `aux_dt`
/// (rad or m).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorVariable {
    pub speed: f64,
    pub aux: f64,
}

impl MotorVariable {
    fn valid(&self) -> bool {
        self.speed.is_finite() && self.aux.is_finite()
    }
}

/// The shafts, their items and the motor variables of one system.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ShaftSet {
    shafts: Vec<Shaft>,
    accelerations: Vec<f64>,
    links: Vec<ShaftLink>,
    loads: Vec<ShaftLoad>,
    motors: Vec<MotorVariable>,
    // The rows of the shaft items in the last step and their multipliers.
    reactions: Vec<f64>,
}

fn shaft_valid(s: &Shaft) -> bool {
    s.inertia.is_finite()
        && s.inertia > 0.
        && (1. / s.inertia).is_finite()
        && s.angle.is_finite()
        && s.speed.is_finite()
        && s.torque.is_finite()
}

impl ShaftSet {
    /// `AddShaft`: the index of the new shaft, or `None` with nothing added
    /// for more than [`MAX_SHAFTS`] shafts, an inertia that is not positive
    /// with a finite inverse, or a value that is not finite.
    pub fn add_shaft(&mut self, shaft: Shaft) -> Option<usize> {
        if self.shafts.len() >= MAX_SHAFTS || !shaft_valid(&shaft) {
            return None;
        }
        self.shafts.push(shaft);
        self.accelerations.push(0.);
        Some(self.shafts.len() - 1)
    }

    /// Replace shaft `index` (inertia, angle, speed, applied load, fixed).
    /// False, with nothing changed, as [`Self::add_shaft`] refuses or for
    /// an index out of range.
    pub fn set_shaft(&mut self, index: usize, shaft: Shaft) -> bool {
        let ok = index < self.shafts.len() && shaft_valid(&shaft);
        if ok {
            self.shafts[index] = shaft;
        }
        ok
    }

    pub fn shafts(&self) -> &[Shaft] {
        &self.shafts
    }

    /// `GetPosDt2` of every shaft: the speed change of the last step over
    /// the step (`VariablesQbSetSpeed`), rad/s².
    pub fn accelerations(&self) -> &[f64] {
        &self.accelerations
    }

    /// `Add` of a shaft item whose shafts and body exist (`bodies` bodies).
    /// The index of the item, or `None` with nothing added.
    pub fn add_link(&mut self, link: ShaftLink, bodies: usize) -> Option<usize> {
        let ok = self.links.len() < MAX_SHAFT_LINKS
            && link.shafts().iter().all(|&s| s < self.shafts.len())
            && link.body().is_none_or(|b| b < bodies);
        if !ok {
            return None;
        }
        self.links.push(link);
        Some(self.links.len() - 1)
    }

    pub fn links(&self) -> &[ShaftLink] {
        &self.links
    }

    /// `Add` of an item that loads shafts. The index of the item, or `None`
    /// with nothing added for more than [`MAX_SHAFT_LOADS`] items or
    /// [`MAX_CURVE_POINTS`] curve points, a shaft out of range or twice, or
    /// a parameter that [`ShaftLoad::torques`] refuses.
    pub fn add_load(&mut self, load: ShaftLoad) -> Option<usize> {
        let points = self.loads.iter().map(ShaftLoad::points).sum::<usize>() + load.points();
        if self.loads.len() >= MAX_SHAFT_LOADS || points > MAX_CURVE_POINTS {
            return None;
        }
        load.torques(&self.shafts, 0.)?;
        self.loads.push(load);
        Some(self.loads.len() - 1)
    }

    pub fn loads(&self) -> &[ShaftLoad] {
        &self.loads
    }

    /// `AddLink` of a motor with one variable. `None` with nothing added
    /// for more than [`MAX_MOTORS`] motors or a value that is not finite.
    pub fn add_motor(&mut self, motor: MotorVariable) -> Option<usize> {
        if self.motors.len() >= MAX_MOTORS || !motor.valid() {
            return None;
        }
        self.motors.push(motor);
        Some(self.motors.len() - 1)
    }

    /// Set the speed of motor `index` for the next step. False, with
    /// nothing changed, for an index out of range or a speed that is not
    /// finite.
    pub fn set_motor_speed(&mut self, index: usize, speed: f64) -> bool {
        let ok = index < self.motors.len() && speed.is_finite();
        if ok {
            self.motors[index].speed = speed;
        }
        ok
    }

    pub fn motors(&self) -> &[MotorVariable] {
        &self.motors
    }

    /// The reaction of every item after the last step
    /// ([`ShaftLink::reaction`]), N·m; zero before the first step and for
    /// an item added since.
    pub fn reactions(&self) -> Vec<f64> {
        let mut out = self.reactions.clone();
        out.resize(self.links.len(), 0.);
        out
    }

    /// Number of velocity columns: one per shaft and one per motor.
    pub fn columns(&self) -> usize {
        self.shafts.len() + self.motors.len()
    }

    /// The rows that `UpdateOtherPhysics` injects, in the order of `Add`,
    /// for bodies with the rotations `rotation`. With `compiled_quirks` the
    /// row of a [`ShaftLink::BodyTranslation`] is left out.
    pub fn rows(&self, compiled_quirks: bool, rotation: impl Fn(usize) -> Quat) -> Vec<ShaftRow> {
        self.links
            .iter()
            .filter(|l| l.typed() || !compiled_quirks)
            .map(|l| l.row(l.body().map_or(Quat::IDENTITY, &rotation)))
            .collect()
    }

    /// The diagonal of `M^-1` over the shaft columns: `GetInvInertia` of
    /// each shaft. ComputeInvMassMatrix keeps it for a fixed shaft
    /// (ChIterativeSolverMulticore.cpp:110, unlike the zero of an inactive
    /// body at :84), so that the rows move the other shafts as if the fixed
    /// one were free, although the scatter then leaves the fixed shaft
    /// where it was. With `compiled_quirks` false a fixed shaft has zero
    /// inverse inertia, as `ChShaft::SetFixed` documents (no rotation).
    pub fn inverse_inertia(&self, compiled_quirks: bool) -> Vec<f64> {
        self.shafts
            .iter()
            .map(|s| {
                if s.fixed && !compiled_quirks {
                    0.
                } else {
                    1. / s.inertia
                }
            })
            .collect()
    }

    /// `UpdateOtherPhysics`, `UpdateShafts` and `UpdateMotorLinks`: append
    /// the speed of every shaft and motor to `v` and its force over the
    /// step to `hf` (`VariablesFbLoadForces` into a cleared force: the
    /// torques of the [`ShaftLoad`]s at `time`, then the applied load, the
    /// imposed speed of a motor, times `dt`). `None` for a load that is not
    /// finite.
    pub fn load(&self, time: f64, dt: f64, v: &mut Vec<f64>, hf: &mut Vec<f64>) -> Option<()> {
        let mut force = vec![0.; self.shafts.len()];
        for item in &self.loads {
            for (shaft, torque) in item.torques(&self.shafts, time)? {
                force[shaft] += torque * dt;
            }
        }
        for (s, f) in self.shafts.iter().zip(force) {
            v.push(s.speed);
            hf.push(f + s.torque * dt);
        }
        for m in &self.motors {
            v.push(m.aux);
            hf.push(0. + m.speed * dt);
        }
        Some(())
    }

    /// The scatter of `AdvanceDynamics`: an active shaft takes its new
    /// speed `velocity[i]`, advances its angle by speed × `dt`
    /// (`VariablesQbIncrementPosition`) and sets its acceleration
    /// (`VariablesQbSetSpeed`); a motor variable takes its new value. The
    /// reactions of the items come from `multipliers` (one per row of
    /// [`Self::rows`]); an item without a row has none.
    /// `None`, with nothing changed, for a size mismatch or a non-finite
    /// result.
    pub fn advance(
        &self,
        velocity: &[f64],
        multipliers: &[f64],
        dt: f64,
        compiled_quirks: bool,
    ) -> Option<Self> {
        let ns = self.shafts.len();
        let injected = |l: &ShaftLink| l.typed() || !compiled_quirks;
        let rows = self.links.iter().filter(|l| injected(l)).count();
        if velocity.len() != self.columns() || multipliers.len() != rows {
            return None;
        }
        let mut out = self.clone();
        for (i, s) in out.shafts.iter_mut().enumerate() {
            if s.fixed {
                continue;
            }
            let speed = velocity[i];
            let old = s.speed;
            s.angle += speed * dt;
            s.speed = speed;
            out.accelerations[i] = (s.speed - old) / dt;
        }
        for (m, &v) in out.motors.iter_mut().zip(&velocity[ns..]) {
            m.aux = v;
        }
        let mut multipliers = multipliers.iter();
        out.reactions = self
            .links
            .iter()
            .map(|l| match injected(l) {
                true => l.reaction(*multipliers.next()?, dt),
                false => Some(0.),
            })
            .collect::<Option<_>>()?;
        let ok = out
            .shafts
            .iter()
            .all(|s| s.angle.is_finite() && s.speed.is_finite())
            && out.accelerations.iter().all(|a| a.is_finite())
            && out.motors.iter().all(MotorVariable::valid)
            && out.reactions.iter().all(|r| r.is_finite());
        ok.then_some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_follow_the_jacobians_of_each_item() {
        let g = ShaftLink::gear(3, 1, -2.).unwrap();
        assert_eq!(
            g.row(Quat::IDENTITY),
            ShaftRow::ShaftShaft {
                shafts: [3, 1],
                cq: [-2., -1.]
            }
        );
        let b = ShaftLink::gearbox(0, 1, 2, Vec3::new(2., 0., 0.), 0.25).unwrap();
        let ShaftRow::ShaftShaftBody { cq, cq_body, .. } = b.row(Quat::IDENTITY) else {
            panic!()
        };
        assert_eq!(cq, [0.25, -1.]);
        assert_eq!(cq_body, [0., 0., 0., 1.5, 0., 0.]);
        let a = ShaftLink::gearbox_angled(0, 1, 2, [Vec3::X, Vec3::Y], 1.5).unwrap();
        let ShaftRow::ShaftShaftBody { cq_body, .. } = a.row(Quat::IDENTITY) else {
            panic!()
        };
        assert_eq!(cq_body, [0., 0., 0., 1.5, -1., 0.]);
        let p = ShaftLink::planetary_ordinary([0, 1, 2], -0.5).unwrap();
        assert_eq!(
            p.row(Quat::IDENTITY),
            ShaftRow::ShaftShaftShaft {
                shafts: [0, 1, 2],
                cq: [1.5, -0.5, -1.]
            }
        );
        let r = ShaftLink::body_rotation(0, 1, Vec3::new(0., 0., 2.)).unwrap();
        assert_eq!(
            r.row(Quat::IDENTITY),
            ShaftRow::ShaftBody {
                shaft: 0,
                body: 1,
                cq_shaft: -1.,
                cq_body: [0., 0., 0., 0., 0., 1.]
            }
        );
        assert_eq!(r.reaction(0.5, 0.25), Some(-2.));
        assert_eq!(g.reaction(0.5, 0.25), Some(2.));
        assert_eq!(g.reaction(0.5, 0.), None);
    }

    #[test]
    fn invalid_items_are_refused() {
        assert!(ShaftLink::gear(1, 1, 2.).is_none());
        assert!(ShaftLink::gear(0, 1, f64::NAN).is_none());
        assert!(ShaftLink::gearbox(0, 0, 1, Vec3::X, 0.5).is_none());
        assert!(ShaftLink::gearbox(0, 1, 1, Vec3::X * f64::INFINITY, 0.5).is_none());
        assert!(ShaftLink::gearbox_angled(0, 1, 1, [Vec3::X, Vec3::X * f64::NAN], 1.).is_none());
        assert!(ShaftLink::planetary([0, 1, 1], [1., 1., 1.]).is_none());
        assert!(ShaftLink::planetary([0, 1, 2], [0., 0., 0.]).is_none());
        assert!(ShaftLink::body_rotation(0, 0, Vec3::X * f64::NAN).is_none());
        // Vnorm of a zero vector is the X axis.
        assert_eq!(
            ShaftLink::body_rotation(0, 0, Vec3::ZERO),
            Some(ShaftLink::BodyRotation {
                shaft: 0,
                body: 0,
                direction: Vec3::X
            })
        );
    }

    #[test]
    fn the_set_refuses_invalid_input_unchanged() {
        let mut set = ShaftSet::default();
        assert_eq!(set.add_shaft(Shaft::default()), Some(0));
        let bad = Shaft {
            inertia: 0.,
            ..Shaft::default()
        };
        assert_eq!(set.add_shaft(bad), None);
        assert!(!set.set_shaft(0, bad));
        assert!(!set.set_shaft(1, Shaft::default()));
        let gear = ShaftLink::gear(0, 1, 1.).unwrap();
        assert_eq!(set.add_link(gear, 0), None);
        assert_eq!(set.add_shaft(Shaft::default()), Some(1));
        assert_eq!(set.add_link(gear, 0), Some(0));
        let spin = ShaftLink::body_rotation(0, 2, Vec3::Z).unwrap();
        assert_eq!(set.add_link(spin, 2), None);
        assert_eq!(
            set.add_motor(MotorVariable {
                speed: f64::NAN,
                aux: 0.
            }),
            None
        );
        assert_eq!(set.add_motor(MotorVariable::default()), Some(0));
        assert!(!set.set_motor_speed(1, 1.));
        assert!(!set.set_motor_speed(0, f64::INFINITY));
        assert!(set.set_motor_speed(0, 2.));
        assert_eq!(set.columns(), 3);
        let before = set.clone();
        assert!(set.advance(&[1., 2.], &[0.], 0.1, false).is_none());
        assert!(set.advance(&[1., 2., 3.], &[], 0.1, false).is_none());
        assert!(set
            .advance(&[1., f64::NAN, 3.], &[0.], 0.1, false)
            .is_none());
        assert_eq!(set, before);
    }

    #[test]
    fn a_fixed_shaft_has_zero_inverse_inertia_unless_compiled() {
        let mut set = ShaftSet::default();
        set.add_shaft(Shaft {
            inertia: 0.5,
            fixed: true,
            ..Shaft::default()
        });
        assert_eq!(set.inverse_inertia(false), vec![0.]);
        assert_eq!(set.inverse_inertia(true), vec![2.]);
    }

    #[test]
    fn the_scatter_integrates_active_shafts_and_motors() {
        let mut set = ShaftSet::default();
        set.add_shaft(Shaft {
            inertia: 2.,
            speed: 1.,
            angle: 0.5,
            ..Shaft::default()
        });
        set.add_shaft(Shaft {
            fixed: true,
            speed: 3.,
            ..Shaft::default()
        });
        set.add_motor(MotorVariable { speed: 4., aux: 1. });
        let (mut v, mut hf) = (Vec::new(), Vec::new());
        set.load(0., 0.25, &mut v, &mut hf).unwrap();
        assert_eq!(v, vec![1., 3., 1.]);
        assert_eq!(hf, vec![0., 0., 1.]);
        let out = set.advance(&[2., 7., 2.], &[], 0.25, false).unwrap();
        assert_eq!(out.shafts()[0].angle, 1.);
        assert_eq!(out.shafts()[0].speed, 2.);
        assert_eq!(out.accelerations()[0], 4.);
        // The fixed shaft keeps its state.
        assert_eq!(out.shafts()[1].speed, 3.);
        assert_eq!(out.accelerations()[1], 0.);
        assert_eq!(out.motors()[0].aux, 2.);
    }

    #[test]
    fn the_translation_row_turns_with_the_body() {
        let t = ShaftLink::body_translation(0, 1, Vec3::X * 2., Vec3::Y * 3.).unwrap();
        // A quarter turn about Z takes the X axis of the body to Y; the
        // lever 3 Y x X is -3 Z in body axes.
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let ShaftRow::ShaftBody {
            cq_shaft, cq_body, ..
        } = t.row(Quat::new(h, 0., 0., h))
        else {
            panic!()
        };
        assert_eq!(cq_shaft, -1.);
        for (x, y) in cq_body.iter().zip([0., 1., 0., 0., 0., -3.]) {
            assert!((x - y).abs() < 1e-15, "{cq_body:?}");
        }
        assert_eq!(t.reaction(0.5, 0.25), Some(-2.));
        assert!(ShaftLink::body_translation(0, 1, Vec3::X, Vec3::Y * f64::NAN).is_none());
        assert!(ShaftLink::body_translation(0, 1, Vec3::X * f64::NAN, Vec3::Y).is_none());
        let mut set = ShaftSet::default();
        set.add_shaft(Shaft::default());
        set.add_link(t, 2);
        assert_eq!(set.rows(false, |_| Quat::IDENTITY).len(), 1);
        assert_eq!(set.rows(true, |_| Quat::IDENTITY).len(), 0);
        let out = set.advance(&[1.], &[0.5], 0.25, false).unwrap();
        assert_eq!(out.reactions(), [-2.]);
        let out = set.advance(&[1.], &[], 0.25, true).unwrap();
        assert_eq!(out.reactions(), [0.]);
    }
}
