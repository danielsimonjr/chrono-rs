//! ChLinkMotorRotationDriveline and ChLinkMotorLinearDriveline: motors whose effort comes from a train of shafts. The two
//! bodies are held by the rows of ChLinkMateGeneric. Each inner shaft follows the motion of one body along or about the Z axis
//! of frame B. That axis (and, for a translation, the point) is found again from frame B at every step, so each inner shaft
//! resolves to an ordinary coupling of the step.
use super::{Coupling, Couplings, System, Train};
use crate::{
    joints::Joint,
    math::{Frame, Quat, Vec3},
    physics::Body,
    shaft::Shaft,
};
use std::f64::consts::TAU;

/// What an inner shaft follows, and the position error that its row corrects at the recovery speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum InnerShaft {
    /// Shaft 1 of the rotation motor: the spin of body A. The motor angle stays equal to the angle of this shaft minus the angle
    /// of the shaft `other` (shaft 2).
    RotationA { other: usize },
    /// Shaft 2 of the rotation motor: the spin of body B, without a position error.
    RotationB,
    /// Shaft 1 of the linear motor: the speed of body A. The motor position stays equal to the position of this shaft.
    LinearA,
    /// Linear shaft 2 of the linear motor: the speed of body B. C++ drives its position to zero.
    LinearB,
    /// Rotational shaft 2 of the linear motor: the spin of body B about `direction` in frame B. C++ drives its angle to zero.
    LinearSpinB { direction: Vec3 },
}

/// One inner shaft of a driveline motor. The frames are in the axes of their bodies A and B.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DrivelineShaft {
    pub shaft: usize,
    pub bodies: [usize; 2],
    pub frames: [Frame; 2],
    pub kind: InnerShaft,
}

/// Rotation of `rel` about Z, on the turn nearest to `target`. ChLinkMotorRotation counts the turns from update to update. Both
/// give the same angle while the angle error of the motor is below half a turn.
fn motor_angle(rel: Quat, target: f64) -> f64 {
    let v = rel.vector();
    let sin = v.norm();
    let half = if rel.w < 0. {
        (-sin).atan2(-rel.w)
    } else {
        sin.atan2(rel.w)
    };
    let angle = if sin > 1e-15 {
        2. * half * v.z / sin
    } else {
        2. * v.z
    };
    angle + TAU * ((target - angle) / TAU).round()
}

impl DrivelineShaft {
    fn world_frames(self, bodies: &[Body]) -> Option<[Frame; 2]> {
        let [a, b] = self.bodies;
        if a == b {
            return None;
        }
        let place = |id: usize, local: Frame| {
            let body = bodies.get(id)?;
            Some(Frame {
                position: body.point_to_world(local.position),
                rotation: body.frame().rotation * local.rotation,
            })
        };
        Some([place(a, self.frames[0])?, place(b, self.frames[1])?])
    }

    /// The coupling that this shaft has in the coming step.
    pub(super) fn resolve(self, bodies: &[Body]) -> Option<Coupling> {
        let [_, hub] = self.world_frames(bodies)?;
        let (body, direction) = match self.kind {
            InnerShaft::RotationA { .. } | InnerShaft::LinearA => (self.bodies[0], Vec3::Z),
            InnerShaft::RotationB | InnerShaft::LinearB => (self.bodies[1], Vec3::Z),
            InnerShaft::LinearSpinB { direction } => (self.bodies[1], direction),
        };
        let shaft = self.shaft;
        let rigid = bodies.get(body)?;
        let axis = rigid.direction_to_local(hub.rotation.rotate(direction));
        Some(match self.kind {
            InnerShaft::LinearA | InnerShaft::LinearB => Coupling::Translation {
                shaft,
                body,
                axis,
                point: rigid.point_to_local(hub.position),
            },
            _ => Coupling::Rotation { shaft, body, axis },
        })
    }

    /// Bias of the row `shaft speed - body speed + bias = 0`: the position error over the step, at most `speed`.
    pub(super) fn bias(
        self,
        bodies: &[Body],
        shafts: &[Shaft],
        dt: f64,
        speed: f64,
    ) -> Option<f64> {
        let position = shafts.get(self.shaft)?.angle;
        let [first, second] = self.world_frames(bodies)?;
        let error = match self.kind {
            InnerShaft::RotationA { other } => {
                let target = position - shafts.get(other)?.angle;
                motor_angle(second.rotation.conjugate() * first.rotation, target) - target
            }
            InnerShaft::RotationB => return Some(0.),
            InnerShaft::LinearA => {
                let gap = first.position - second.position;
                second.rotation.conjugate().rotate(gap).z - position
            }
            InnerShaft::LinearB | InnerShaft::LinearSpinB { .. } => -position,
        };
        error
            .is_finite()
            .then(|| -(error / dt).clamp(-speed, speed))
    }
}

/// Bodies held by a rotation motor, as ChLinkMotorRotation::SpindleConstraint. The motor turns body A about Z of frame B.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Spindle {
    Free,
    #[default]
    Revolute,
    Cylindrical,
    Oldham,
}

impl Spindle {
    /// Every spindle, in the order of the C++ enumeration and of the Wasm codes.
    pub(crate) const ALL: [Self; 4] = [Self::Free, Self::Revolute, Self::Cylindrical, Self::Oldham];

    /// Rows x, y, z, rx, ry, rz of the spindle; the motor adds its own rz row.
    pub(crate) fn mask(self) -> [bool; 6] {
        match self {
            Self::Free => [false; 6],
            Self::Revolute => [true, true, true, true, true, false],
            Self::Cylindrical => [true, true, false, true, true, false],
            Self::Oldham => [false, false, false, true, true, false],
        }
    }

    /// ChLinkMotorRotation::GetSpindleTypeString: "free", "revolute", "cylindrical" or "oldham", the names that the Wasm
    /// interface takes.
    pub fn type_string(self) -> &'static str {
        match self {
            Self::Free => "free",
            Self::Revolute => "revolute",
            Self::Cylindrical => "cylindrical",
            Self::Oldham => "oldham",
        }
    }

    /// ChLinkMotorRotationDriveline::GetNumConstraints (and GetNumConstraintsBilateral, every row being bilateral): the rows of
    /// the spindle and one row for each of the two inner shafts.
    pub fn driveline_constraints(self) -> usize {
        rows(self.mask()) + 2
    }
}

fn rows(mask: [bool; 6]) -> usize {
    mask.into_iter().filter(|&held| held).count()
}

/// Bodies held by a linear motor, as ChLinkMotorLinear::GuideConstraint. The motor moves body A along Z of frame B.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Guide {
    Free,
    #[default]
    Prismatic,
    Spherical,
}

impl Guide {
    /// Rows x, y, z, rx, ry, rz of the guide; the motor adds its own z row.
    pub(crate) fn mask(self) -> [bool; 6] {
        match self {
            Self::Free => [false; 6],
            Self::Prismatic => [true, true, false, true, true, true],
            Self::Spherical => [true, true, false, false, false, false],
        }
    }

    /// Every guide, in the order of the C++ enumeration and of the Wasm codes.
    pub const ALL: [Self; 3] = [Self::Free, Self::Prismatic, Self::Spherical];

    /// ChLinkMotorLinear::GetGuideTypeString: "free", "prismatic" or "spherical", the names that the Wasm interface takes.
    pub fn type_string(self) -> &'static str {
        match self {
            Self::Free => "free",
            Self::Prismatic => "prismatic",
            Self::Spherical => "spherical",
        }
    }

    /// ChLinkMotorLinearDriveline::GetNumConstraints (and GetNumConstraintsBilateral): the rows of the guide and one row for
    /// each of the three inner shafts.
    pub fn driveline_constraints(self) -> usize {
        rows(self.mask()) + 3
    }
}

/// Handles of a driveline motor: the joint that holds the bodies, the inner shafts in the train, and their couplings. Connect
/// the inner shafts with gears, clutches or loads. The reaction of a coupling is the effort on its shaft; the C++ getters
/// `GetInnerTorque1` and `GetInnerForce1` give the opposite sign.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Driveline {
    pub joint: usize,
    pub shafts: Vec<usize>,
    pub couplings: Vec<usize>,
    /// GetNumConstraints: the rows of the joint and of the inner shafts.
    pub constraints: usize,
}

impl Driveline {
    /// GetNumCoordsPosLevel: one position coordinate for each inner shaft, 2 for the rotation motor and 3 for the linear one.
    pub fn num_coords_pos_level(&self) -> usize {
        self.shafts.len()
    }

    /// GetNumConstraints and GetNumConstraintsBilateral, which agree because every row is bilateral.
    pub fn num_constraints(&self) -> usize {
        self.constraints
    }
}

impl Couplings {
    /// ChLinkMotorRotationDriveline between two bodies, with world frames at the current poses. Two new shafts of the given
    /// inertia (1 kg·m² in C++) join the train at angle zero: shaft 1 on body A, shaft 2 on body B. Returns None and changes
    /// nothing for an invalid argument.
    pub fn add_rotation_driveline(
        &mut self,
        bodies: [usize; 2],
        frames: [Frame; 2],
        spindle: Spindle,
        inertia: [f64; 2],
        world: &mut System,
        train: &mut Train,
    ) -> Option<Driveline> {
        let other = train.shafts.len() + 1;
        let kinds = [InnerShaft::RotationA { other }, InnerShaft::RotationB];
        self.add_driveline(
            (bodies, frames),
            (spindle.mask(), spindle.driveline_constraints()),
            (&inertia, &kinds),
            world,
            train,
        )
    }

    /// ChLinkMotorLinearDriveline between two bodies, with world frames at the current poses. Three new shafts join the train at
    /// position zero: the linear shaft 1 on body A and the linear shaft 2 on body B (masses in kg, positions in m), then the
    /// rotational shaft 2 on body B about `direction` in frame B (Z in C++). Returns None and changes nothing for an invalid
    /// argument.
    #[allow(clippy::too_many_arguments)]
    pub fn add_linear_driveline(
        &mut self,
        bodies: [usize; 2],
        frames: [Frame; 2],
        guide: Guide,
        direction: Vec3,
        inertia: [f64; 3],
        world: &mut System,
        train: &mut Train,
    ) -> Option<Driveline> {
        let kinds = [
            InnerShaft::LinearA,
            InnerShaft::LinearB,
            InnerShaft::LinearSpinB { direction },
        ];
        self.add_driveline(
            (bodies, frames),
            (guide.mask(), guide.driveline_constraints()),
            (&inertia, &kinds),
            world,
            train,
        )
    }

    fn add_driveline(
        &mut self,
        ([a, b], frames): ([usize; 2], [Frame; 2]),
        (mask, constraints): ([bool; 6], usize),
        (inertia, kinds): (&[f64], &[InnerShaft]),
        world: &mut System,
        train: &mut Train,
    ) -> Option<Driveline> {
        let unit = |f: Frame| f.rotation.is_finite() && (f.rotation.norm() - 1.).abs() <= 1e-10;
        if !frames.into_iter().all(unit) || !inertia.iter().all(|i| i.is_finite() && *i > 0.) {
            return None;
        }
        let joint = Joint::mate(a, b, frames[0], frames[1], mask, world.bodies())?;
        let local = |id: usize, frame: Frame| {
            let body = world.body(id)?;
            Some(Frame {
                position: body.point_to_local(frame.position),
                rotation: body.frame().rotation.conjugate() * frame.rotation,
            })
        };
        let frames = [local(a, frames[0])?, local(b, frames[1])?];
        let (first, start) = (train.shafts.len(), self.links.len());
        train.shafts.extend(inertia.iter().map(|&inertia| Shaft {
            inertia,
            angle: 0.,
            speed: 0.,
            torque: 0.,
            fixed: false,
        }));
        let added = kinds.iter().enumerate().all(|(i, &kind)| {
            let link = DrivelineShaft {
                shaft: first + i,
                bodies: [a, b],
                frames,
                kind,
            };
            self.add(Coupling::Driveline(link), world, train).is_some()
        });
        if !added {
            self.links.truncate(start);
            train.shafts.truncate(first);
            return None;
        }
        world.joints.push(joint);
        Some(Driveline {
            joint: world.joints.len() - 1,
            shafts: (first..first + kinds.len()).collect(),
            couplings: (start..start + kinds.len()).collect(),
            constraints,
        })
    }

    /// ChLinkMotorLinearDriveline::GetInnerShaft2RotDirection: the axis of the rotational shaft 2 in frame B, as it was given
    /// (not normalized). `coupling` is any coupling of the motor. None for another coupling.
    pub fn inner_shaft2_rot_direction(&self, coupling: usize) -> Option<Vec3> {
        // The three couplings of a linear motor are consecutive: linear shaft 1, linear shaft 2, rotational shaft 2.
        let ahead = match *self.links.get(coupling)? {
            Coupling::Driveline(DrivelineShaft { kind, .. }) => match kind {
                InnerShaft::LinearA => 2,
                InnerShaft::LinearB => 1,
                InnerShaft::LinearSpinB { .. } => 0,
                InnerShaft::RotationA { .. } | InnerShaft::RotationB => return None,
            },
            _ => return None,
        };
        match *self.links.get(coupling + ahead)? {
            Coupling::Driveline(DrivelineShaft {
                kind: InnerShaft::LinearSpinB { direction },
                ..
            }) => Some(direction),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pair() -> Vec<Body> {
        let mut a = Body::new(2., Vec3::new(0.1, 0.2, 0.3)).unwrap();
        a.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 0.).normalized(), 0.5);
        let mut b = Body::new(5., Vec3::new(-0.4, 0.1, 0.2)).unwrap();
        b.orientation = Quat::from_axis_angle(Vec3::new(0., 1., 1.).normalized(), -0.7);
        vec![a, b]
    }

    fn inner(kind: InnerShaft) -> DrivelineShaft {
        let tilt = Quat::from_axis_angle(Vec3::new(0., 0., 1.), 0.3);
        DrivelineShaft {
            shaft: 0,
            bodies: [0, 1],
            frames: [
                Frame::new(Vec3::new(0.02, 0., 0.1), tilt),
                Frame::new(Vec3::new(0., 0.05, 0.), Quat::from_axis_angle(Vec3::X, 0.4)),
            ],
            kind,
        }
    }

    // ChLinkMotorRotationDriveline::Update and ChLinkMotorLinearDriveline::Update: every inner shaft turns or slides about the Z
    // axis of frame B (the spin of the linear motor about its own direction), expressed in the axes of its body.
    #[test]
    fn resolve_puts_each_inner_shaft_on_frame_b() {
        let bodies = pair();
        let hub = bodies[1].frame().rotation * Quat::from_axis_angle(Vec3::X, 0.4);
        let origin = bodies[1].point_to_world(Vec3::new(0., 0.05, 0.));
        let spin = Vec3::new(0.3, -0.4, 1.2);
        let cases = [
            (InnerShaft::RotationA { other: 1 }, 0, Vec3::Z, false),
            (InnerShaft::RotationB, 1, Vec3::Z, false),
            (InnerShaft::LinearA, 0, Vec3::Z, true),
            (InnerShaft::LinearB, 1, Vec3::Z, true),
            (InnerShaft::LinearSpinB { direction: spin }, 1, spin, false),
        ];
        for (kind, body, local, linear) in cases {
            let world = hub.rotate(local);
            let expected = bodies[body].direction_to_local(world);
            match (inner(kind).resolve(&bodies).unwrap(), linear) {
                (
                    Coupling::Rotation {
                        shaft,
                        body: id,
                        axis,
                    },
                    false,
                ) => {
                    assert_eq!((shaft, id), (0, body));
                    assert!((axis - expected).norm() < 1e-15, "{kind:?}");
                }
                (
                    Coupling::Translation {
                        shaft,
                        body: id,
                        axis,
                        point,
                    },
                    true,
                ) => {
                    assert_eq!((shaft, id), (0, body));
                    assert!((axis - expected).norm() < 1e-15, "{kind:?}");
                    assert!((bodies[body].point_to_world(point) - origin).norm() < 1e-15);
                }
                (other, _) => panic!("{kind:?} gave {other:?}"),
            }
        }
        let mut same = inner(InnerShaft::RotationB);
        same.bodies = [1, 1];
        assert!(same.resolve(&bodies).is_none());
        same.bodies = [0, 2];
        assert!(same.resolve(&bodies).is_none());
    }

    // IntLoadConstraint_C of the driveline motors: the motor position minus the position of inner shaft 1 for the linear motor,
    // the motor angle minus the difference of the two shaft angles for the rotation motor, and minus the position of the
    // shafts of body B that have no reference. Divided by the step and clamped to the recovery speed.
    #[test]
    fn bias_is_the_clamped_position_error_over_the_step() {
        let bodies = pair();
        let [first, second] = inner(InnerShaft::LinearA).world_frames(&bodies).unwrap();
        let gap = second
            .rotation
            .conjugate()
            .rotate(first.position - second.position)
            .z;
        let angle = motor_angle(second.rotation.conjugate() * first.rotation, 0.);
        let shaft = |angle| Shaft {
            inertia: 1.,
            angle,
            speed: 0.,
            torque: 0.,
            fixed: false,
        };
        let shafts = [shaft(0.25), shaft(-0.5)];
        let (dt, wide, tight) = (1e-2, 1e3, 0.5);
        let cases = [
            (InnerShaft::LinearA, gap - 0.25),
            (InnerShaft::LinearB, -0.25),
            (InnerShaft::LinearSpinB { direction: Vec3::X }, -0.25),
            (InnerShaft::RotationA { other: 1 }, angle - 0.75),
            (InnerShaft::RotationB, 0.),
        ];
        for (kind, error) in cases {
            let link = inner(kind);
            let free = link.bias(&bodies, &shafts, dt, wide).unwrap();
            assert!(
                (free + error / dt).abs() < 1e-12,
                "{kind:?}: {free} against {}",
                -error / dt
            );
            let clamped = link.bias(&bodies, &shafts, dt, tight).unwrap();
            let expected = if error == 0. {
                0.
            } else {
                -tight * error.signum()
            };
            assert_eq!(clamped, expected, "{kind:?}");
        }
        let missing = inner(InnerShaft::RotationA { other: 5 });
        assert!(missing.bias(&bodies, &shafts, dt, wide).is_none());
    }

    #[test]
    fn constraint_counts_add_the_inner_shafts_to_the_held_rows() {
        let spindles: Vec<usize> = Spindle::ALL
            .iter()
            .map(|s| s.driveline_constraints())
            .collect();
        assert_eq!(spindles, [2, 7, 6, 4]);
        let guides: Vec<usize> = Guide::ALL
            .iter()
            .map(|g| g.driveline_constraints())
            .collect();
        assert_eq!(guides, [3, 8, 5]);
    }

    #[test]
    fn motor_angle_follows_the_nearest_turn() {
        for turns in [-3., 0., 5.] {
            for angle in [-3., -1., 0., 0.5, 3.] {
                let rel = Quat::from_axis_angle(Vec3::Z, angle);
                for sign in [1., -1.] {
                    let rel = Quat::new(sign * rel.w, sign * rel.x, sign * rel.y, sign * rel.z);
                    let full = angle + TAU * turns;
                    assert!((motor_angle(rel, full + 0.1) - full).abs() < 1e-12);
                }
            }
        }
    }
}
