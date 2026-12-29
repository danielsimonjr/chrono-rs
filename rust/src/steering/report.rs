//! What the ChPart methods of a steering, an anti-roll bar, a balancer or a wheel brake report: PopulateComponentList,
//! LogConstraintViolations, GetMass, GetCOMFrame, GetInertia, GetTransform and AddVisualizationAssets.
use super::{
    steering_state, PitmanArm, PitmanColumn, PitmanSpec, Rack, RackSpec, RotaryArm, RotarySpec,
};
use crate::{
    antiroll::{AntirollBar, AntirollBarSpec},
    axle::{LinkShape, NamedViolation, PartInertia, VisualBox, VisualCylinder, VisualLink},
    brake::ShaftBrake,
    joints::{Joint, JointViolation},
    math::{Frame, Quat, Vec3},
    physics::System,
    wheeled::{part_inertia, Balancer, BalancerSpec, Steering},
};

// `offset` of ChRackPinion::Construct in m.
const MARKER: f64 = 2.;

/// An installed subsystem with the description it came from.
#[derive(Clone, Copy, Debug)]
pub enum Subsystem<'a> {
    /// ChRackPinion.
    Rack(&'a RackSpec, &'a Rack),
    /// ChPitmanArm.
    Pitman(&'a PitmanSpec, &'a PitmanArm),
    /// ChPitmanArmShafts.
    Column(&'a PitmanSpec, &'a PitmanColumn),
    /// ChRotaryArm.
    Rotary(&'a RotarySpec, &'a RotaryArm),
    /// ChAntirollBarRSD.
    Antiroll(&'a AntirollBarSpec, &'a AntirollBar),
    /// ChBalancer.
    Balancer(&'a BalancerSpec, &'a Balancer),
    /// ChBrakeShafts.
    BrakeShafts(&'a ShaftBrake),
    /// ChBrakeSimple, by its brake joint.
    BrakeSimple(usize),
}

/// ChPart::PopulateComponentList: the IDs of the parts that the subsystem adds.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Components {
    /// Bodies of the [System].
    pub bodies: Vec<usize>,
    /// Shafts of the train.
    pub shafts: Vec<usize>,
    /// Joints of the [System] by the C++ member or log name. A steering motor is one joint in C++; here its ID is that
    /// of the hinge, and the drive follows it.
    pub joints: Vec<(&'static str, usize)>,
    /// Links between shafts (ChShaftsCouple), in the C++ order.
    pub couples: Vec<usize>,
    /// Bushings that replace joints.
    pub bushings: Vec<usize>,
}

/// The shapes that AddVisualizationAssets(PRIMITIVES) adds. They carry no color.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SubsystemShapes {
    pub cylinders: Vec<VisualCylinder>,
    pub boxes: Vec<VisualBox>,
    pub links: Vec<VisualLink>,
}

fn rack_joints(a: &Rack) -> Vec<(&'static str, usize)> {
    vec![("Prismatic", a.guide), ("Actuator", a.actuator)]
}

fn pitman_joints(a: &PitmanArm) -> Vec<(&'static str, usize)> {
    vec![
        ("Motor", a.hinge),
        ("Revolute-spherical", a.idler),
        ("Universal", a.universal),
    ]
}

fn column_joints(a: &PitmanColumn) -> Vec<(&'static str, usize)> {
    vec![
        ("Revolute", a.hinge),
        ("Revolute-spherical", a.idler),
        ("Universal", a.universal),
    ]
}

fn rotary_joints(a: &RotaryArm) -> Vec<(&'static str, usize)> {
    vec![("Motor", a.hinge)]
}

impl Steering {
    /// LogConstraintViolations of the steering of a vehicle, as [Subsystem::constraint_violations]. An articulated
    /// vehicle reports the joint and the actuator of its chassis connector. None for a joint outside `world`.
    pub fn constraint_violations(&self, world: &System) -> Option<Vec<NamedViolation>> {
        let joints = match self {
            Self::Rack(a) => rack_joints(a),
            Self::Rotary(a) => rotary_joints(a),
            Self::Pitman(a) => pitman_joints(a),
            Self::Column(a) => column_joints(a),
            Self::Articulated {
                joint, actuator, ..
            } => vec![("Connector", *joint), ("Actuator", *actuator)],
        };
        violations(world, joints, matches!(self, Self::Rack(_)))
    }
}

// The violations of the named joints, None for a joint outside `world`. `rack`: the drive is the actuator of a ChRackPinion,
// whose markers lie [MARKER] apart.
fn violations(
    world: &System,
    joints: Vec<(&'static str, usize)>,
    rack: bool,
) -> Option<Vec<NamedViolation>> {
    joints
        .into_iter()
        .map(|(name, joint)| {
            let violation = match world.joints.get(joint)? {
                Joint::Drive(drive) if rack => {
                    let distance = drive.rack_distance(world.bodies(), -MARKER * Vec3::Y)?;
                    let target = steering_state(world, joint)?.target;
                    JointViolation {
                        position: (distance - MARKER + target).abs(),
                        rotation: 0.,
                    }
                }
                Joint::Drive(_) => {
                    let s = steering_state(world, joint)?;
                    JointViolation {
                        position: (s.displacement - s.target).abs(),
                        rotation: 0.,
                    }
                }
                other => other.violation(world.bodies())?,
            };
            Some(NamedViolation {
                name: name.into(),
                joint,
                violation,
            })
        })
        .collect()
}

impl Subsystem<'_> {
    pub fn components(&self) -> Components {
        let mut c = Components::default();
        match *self {
            Self::Rack(_, a) => {
                c.bodies = vec![a.link];
                c.joints = rack_joints(a);
            }
            Self::Pitman(_, a) => {
                c.bodies = vec![a.link, a.arm];
                c.joints = pitman_joints(a);
            }
            Self::Column(_, a) => {
                c.bodies = vec![a.link, a.arm];
                c.shafts = a.shafts.to_vec();
                c.joints = column_joints(a);
                c.couples = vec![a.motor, a.gear, a.column];
            }
            Self::Rotary(_, a) => {
                c.bodies = vec![a.link];
                c.joints = rotary_joints(a);
            }
            Self::Antiroll(_, a) => {
                c.bodies = a.arms.to_vec();
                c.joints = vec![
                    ("Chassis revolute", a.hinges[0]),
                    ("Central revolute", a.hinges[1]),
                    ("Droplink distance (left)", a.droplinks[0]),
                    ("Droplink distance (right)", a.droplinks[1]),
                ];
            }
            Self::Balancer(_, a) => {
                c.bodies = a.beams.to_vec();
                let names = ["Left revolute", "Right revolute"];
                if let Some(hinges) = a.hinges {
                    c.joints = names.into_iter().zip(hinges).collect();
                }
                c.bushings = a.bushings.into_iter().flatten().collect();
            }
            Self::BrakeShafts(a) => {
                c.shafts = vec![a.shaft];
                c.couples = vec![a.clutch];
            }
            Self::BrakeSimple(id) => c.joints = vec![("Brake", id)],
        }
        c
    }

    /// LogConstraintViolations at the current poses: every joint of [Self::components]. The position of the rack
    /// actuator is the distance of its markers (ChLinkLockLinActuator) minus the offset and the target: the moving marker
    /// is 2 m from the center of the rack on the negative Y side (ChRackPinion.cpp:86-94), so the distance falls as the
    /// rack moves along Y. The C++ log has no line for a steering motor or a balancer pin. None for
    /// a joint outside `world`.
    pub fn constraint_violations(&self, world: &System) -> Option<Vec<NamedViolation>> {
        let joints = match self {
            Self::BrakeSimple(_) => Vec::new(),
            _ => self.components().joints,
        };
        violations(world, joints, matches!(self, Self::Rack(..)))
    }

    /// GetMass, GetCOMFrame, GetInertia and GetTransform of the bodies at their current poses. `mount` is the location
    /// and rotation of the subsystem in the chassis reference frame `chassis`; the anti-roll bar and the balancer turn
    /// with the chassis and ignore the rotation. None for a brake, which has no mass, or a body outside `world`.
    ///
    /// With `compiled_quirks` the center and inertia of a rack and a rotary arm are those of
    /// ChRackPinion::InitializeInertiaProperties and ChRotaryArm::InitializeInertiaProperties, which
    /// UpdateInertiaProperties does not refresh when the link moves.
    pub fn inertia_properties(
        &self,
        world: &System,
        chassis: Frame,
        mount: Frame,
        compiled_quirks: bool,
    ) -> Option<PartInertia> {
        let mount = match self {
            Self::Antiroll(..) | Self::Balancer(..) => Frame::new(mount.position, Quat::IDENTITY),
            Self::BrakeShafts(_) | Self::BrakeSimple(_) => return None,
            _ => mount,
        };
        let transform = chassis * mount;
        let p = part_inertia(world, &self.components().bodies, transform)?;
        let (com, inertia) = match self {
            Self::Rack(s, _) if compiled_quirks => {
                let i = s.inertia;
                let diagonal = [[i.x, 0., 0.], [0., i.y, 0.], [0., 0., i.z]];
                (s.com * Vec3::Y, diagonal)
            }
            Self::Rotary(s, _) if compiled_quirks => {
                ((s.pivot + s.draglink) * 0.5, s.tensor(mount.rotation))
            }
            _ => (p.com, p.inertia),
        };
        Some(PartInertia {
            mass: p.mass,
            com,
            inertia,
            transform,
        })
    }

    /// AddVisualizationAssets(PRIMITIVES) right after installation, or RemoveVisualizationAssets (no shapes) with
    /// `primitives` false; `chassis` and `mount` as in [Self::inertia_properties]. The brakes draw nothing.
    pub fn visual_shapes(
        &self,
        world: &System,
        chassis: Frame,
        mount: Frame,
        primitives: bool,
    ) -> Option<SubsystemShapes> {
        let mut out = SubsystemShapes::default();
        if !primitives {
            return Some(out);
        }
        let frame = chassis * mount;
        let local = |body: usize, p: Vec3| {
            let b = world.body(body)?;
            Some(b.frame().inverse_transform_point(frame.transform_point(p)))
        };
        let rod = |body, a, b, radius| {
            Some(VisualCylinder {
                body,
                ends: [local(body, a)?, local(body, b)?],
                radius,
            })
        };
        match *self {
            Self::Rack(s, a) => {
                world.body(a.link)?;
                let half = 0.5 * s.length * Vec3::Y;
                out.cylinders.push(VisualCylinder {
                    body: a.link,
                    ends: [half, -half],
                    radius: s.radius,
                });
            }
            Self::Pitman(
                s,
                &PitmanArm {
                    link, arm, idler, ..
                },
            )
            | Self::Column(
                s,
                &PitmanColumn {
                    link, arm, idler, ..
                },
            ) => {
                let r = s.link.radius;
                out.cylinders = vec![
                    rod(link, s.universal, s.idler_link, r)?,
                    rod(link, s.universal, s.tierods[0], r)?,
                    rod(link, s.idler_link, s.tierods[1], r)?,
                    rod(arm, s.pivot, s.universal, s.arm.radius)?,
                ];
                out.links = vec![VisualLink::Distance(idler, LinkShape::Segment)];
            }
            Self::Rotary(s, a) => out
                .cylinders
                .push(rod(a.link, s.pivot, s.draglink, s.radius)?),
            Self::Antiroll(s, a) => {
                for (body, side) in a.arms.into_iter().zip([1., -1.]) {
                    world.body(body)?;
                    let center = Vec3::new(0., -0.5 * side * s.length, 0.);
                    let outer = Vec3::new(0., 0.5 * side * s.length, 0.);
                    let tip = Vec3::new(s.width, outer.y, 0.);
                    let up = 3. * s.radius * Vec3::Z;
                    let ends = [
                        ([center, outer], s.radius),
                        ([outer, tip], s.radius),
                        ([center + up, center - up], 0.5 * s.radius),
                    ];
                    out.cylinders
                        .extend(ends.map(|(ends, radius)| VisualCylinder { body, ends, radius }));
                }
            }
            Self::Balancer(s, a) => {
                for (body, side) in a.beams.into_iter().zip([1., -1.]) {
                    world.body(body)?;
                    out.boxes.push(VisualBox {
                        body,
                        frame: Frame::IDENTITY,
                        size: s.size,
                    });
                    let m = |v: Vec3| Vec3::new(v.x, side * v.y, v.z);
                    let pin = m(s.pin - s.com);
                    let half = 0.7 * s.size.y * m(s.direction.normalized());
                    out.cylinders.push(VisualCylinder {
                        body,
                        ends: [pin - half, pin + half],
                        radius: s.size.z,
                    });
                }
            }
            Self::BrakeShafts(_) | Self::BrakeSimple(_) => {}
        }
        Some(out)
    }
}
