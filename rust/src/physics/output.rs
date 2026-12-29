//! ChSystem::WriteOutput (ChSystem.cpp). The database receives one set, without channels or mesh nodes.
use super::{Item, System};
use crate::{
    chrono_io::{output::*, output_database::OutputDatabase},
    joints::{Joint, Rotation},
    math::Vec3,
    mbs_yaml::output::body_state,
    shaft::Link,
};

impl System {
    /// Snapshot live components in assembly order. Bodies, shafts and registered links carry their object IDs.
    /// Unregistered links and loads have one-based IDs in their respective lists. Joint gaps use the solver's row convention
    /// (see [super::ConstraintRow]); reactions use marker axes when stored, the inward X axes of a rod,
    /// and otherwise world axes at the anchors. System steps retain shaft accelerations.
    /// RotationSpeed and Drive::rotation report the measured multi-turn angle.
    /// Linear drives and steering actuators use the stored relative coordinate.
    pub fn output_components(&self) -> Option<Components> {
        let mut out = Components::default();
        let bodies = self.bodies();
        let id = |i: usize| i32::try_from(i + 1).ok();
        out.bodies.extend(
            bodies
                .iter()
                .filter(|b| !b.is_removed())
                .map(|b| body_state(b, None)),
        );
        if let Some(train) = self.shaft_train() {
            let acceleration = |i| train.motion.get(&i).map_or(0., |m| m.acceleration);
            for i in self.shaft_ids() {
                let shaft = self.shaft(i)?;
                let info = self.shaft_info(i)?;
                out.shafts.push(ShaftState {
                    id: info.identifier() as i32,
                    name: info.name().into_owned(),
                    pos: shaft.angle,
                    vel: shaft.speed,
                    acc: acceleration(i),
                    load: shaft.torque,
                });
            }
            for (i, &link) in train.links.iter().enumerate() {
                let r = train.reactions.get(i).copied().unwrap_or_default();
                let ([a, b], [reaction1, reaction2]) = match link {
                    Link::Planetary { .. } | Link::PhasedPlanetary(_) => continue,
                    Link::PhasedGear(_) => {
                        let g = train.phased_gear_state(i)?;
                        (g.shafts, g.reactions)
                    }
                    Link::DrivenMotor(_) => (train.driven_motor_state(i)?.shafts, [r, -r]),
                    Link::Gear { a, b, ratio } => ([a, b], [ratio * r, -r]),
                    Link::CompliantGear { a, b, .. } => {
                        ([a, b], link.compliant_gear_state(&train.shafts)?.torques)
                    }
                    Link::Motor { a, b, .. }
                    | Link::TorsionLoad { a, b, .. }
                    | Link::Torsion { a, b, .. }
                    | Link::Freewheel { a, b, .. }
                    | Link::ControlledClutch { a, b, .. }
                    | Link::Clutch { a, b, .. } => ([a, b], [r, -r]),
                };
                let (first, second) = (self.shaft(a)?, self.shaft(b)?);
                out.couples.push(CoupleState {
                    id: id(i)?,
                    name: String::new(),
                    shaft1: self.shaft_info(a)?.name().into_owned(),
                    shaft2: self.shaft_info(b)?.name().into_owned(),
                    pos: first.angle - second.angle,
                    vel: first.speed - second.speed,
                    acc: acceleration(a) - acceleration(b),
                    reaction1,
                    reaction2,
                });
            }
        }
        let mut gaps = vec![Vec::new(); self.joints.len()];
        if !self.joints.is_empty() {
            let frames = bodies.iter().map(|b| b.frame()).collect::<Vec<_>>();
            for row in self.joint_rows(&frames, self.time()).ok()? {
                let values = &mut gaps[row.joint];
                values.push(self.joints[row.joint].output_row_sign(values.len()) * row.gap);
            }
        }
        for item in self.links() {
            let link_id = |i| {
                self.registered_link_id(item)
                    .map(|uid| uid as i32)
                    .or_else(|| id(i))
            };
            let name = self.item_name(item).unwrap_or_default().into_owned();
            match item {
                Item::Spring(i) => {
                    let spring = self.spring(i)?;
                    let state = self.spring_state(i)?;
                    out.tsdas.push(TsdaState {
                        id: link_id(i)?,
                        name,
                        point1: self.body(spring.a)?.point_to_world(spring.local_a),
                        point2: self.body(spring.b)?.point_to_world(spring.local_b),
                        length: state.length,
                        velocity: state.velocity,
                        force: state.force,
                    });
                }
                Item::Torsion(i) => {
                    let [torque, angle, velocity] = self.torsion(i)?.state(bodies)?;
                    out.rsdas.push(RsdaState {
                        id: link_id(i)?,
                        name,
                        angle,
                        velocity,
                        torque,
                    });
                }
                Item::Joint(i) => {
                    let joint = self.joints.get(i)?;
                    let reaction = self.link_reaction(i);
                    let motor = match joint {
                        Joint::RotationSpeed(link) => Some((
                            false,
                            link.measured_angle(bodies)?,
                            joint.rotation_speed_rate(bodies)?,
                            reaction
                                .as_ref()
                                .and_then(|r| joint.rotation_speed_torque(r, bodies))
                                .unwrap_or_default(),
                        )),
                        Joint::Drive(d) => d.output_motor(bodies).map(|(linear, pos, vel)| {
                            (linear, pos, vel, self.drive_reaction(i).unwrap_or_default())
                        }),
                        _ => None,
                    };
                    if let Some((linear, pos, vel, load)) = motor {
                        let list = if linear {
                            &mut out.lin_motors
                        } else {
                            &mut out.rot_motors
                        };
                        list.push(MotorState {
                            id: link_id(i)?,
                            name,
                            pos,
                            vel,
                            load,
                        });
                        continue;
                    }
                    // Projected YAML mates have already transported their
                    // stored marker-2 wrench from the reaction scatter.
                    let projected =
                        self.timestepper_type() == crate::timestepper::Type::EulerImplicitProjected;
                    let mate = match (joint, &reaction) {
                        (Joint::MotionImposed(link), Some(r)) if !projected => {
                            Some(link.output_reactions(
                                bodies,
                                self.time(),
                                &r.multipliers,
                                self.compiled_quirks.imposed_reaction_arm,
                            )?)
                        }
                        _ => None,
                    };
                    let loads = reaction
                        .map(|r| r.loads)
                        .or_else(|| self.prismatic_reactions(i))
                        .or_else(|| self.universal_reactions(i));
                    let markers = match *joint {
                        Joint::MotionImposed(link) if projected => Some(link.marker_axes(bodies)?),
                        Joint::Anchored {
                            a,
                            b,
                            rotation:
                                Rotation::LockFixed { marker_a, marker_b }
                                | Rotation::LockRevolute { marker_a, marker_b }
                                | Rotation::UniversalMarkers { marker_a, marker_b },
                            ..
                        } => Some([
                            self.body(a)?.orientation * marker_a,
                            self.body(b)?.orientation * marker_b,
                        ]),
                        _ => None,
                    };
                    let part = |k: usize| {
                        if let Some(w) = mate {
                            return [w[k].force, w[k].torque];
                        }
                        if let Some(tension) = self.distance_reaction(i) {
                            // Each local X axis points towards the opposite anchor.
                            return [Vec3::X * tension, Vec3::ZERO];
                        }
                        let Some(loads) = &loads else {
                            return [Vec3::ZERO; 2];
                        };
                        [loads[k].force, loads[k].torque]
                            .map(|v| markers.map_or(v, |m| m[k].conjugate().rotate(v)))
                    };
                    let [force1, torque1] = part(0);
                    let [force2, torque2] = part(1);
                    out.joints.push(JointState {
                        source: Some(Box::new(*joint)),
                        id: link_id(i)?,
                        name,
                        force1,
                        torque1,
                        force2,
                        torque2,
                        violations: std::mem::take(&mut gaps[i]),
                    });
                }
                _ => {}
            }
        }
        for (i, bushing) in self.bushings.iter().enumerate() {
            let w = bushing.response(bodies)?.wrench;
            out.bushings.push(BushingState {
                id: id(i)?,
                name: String::new(),
                force: Vec3::new(w[0], w[1], w[2]),
                torque: Vec3::new(w[3], w[4], w[5]),
            });
        }
        Some(out)
    }

    /// Write one frame at the system clock. A failed snapshot leaves the database intact.
    pub fn write_output(
        &self,
        frame: i32,
        database: &mut OutputDatabase,
    ) -> Result<(), OutputError> {
        let set = self.output_components().ok_or(OutputError::Components)?;
        database.write(frame, self.time(), &[&set], &[])
    }
}
