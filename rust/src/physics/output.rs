//! ChSystem::WriteOutput (ChSystem.cpp). The database receives one set, without channels or mesh nodes.
use super::{items::Identity, Item, System};
use crate::{
    chrono_io::{output::*, output_database::OutputDatabase},
    joints::{Joint, Rotation},
    math::Vec3,
    mbs_yaml::output::body_state,
    shaft::Link,
};

impl System {
    /// Snapshot live components in assembly order. Links, shaft couples and bushings take an object ID
    /// and default name on first use. The hierarchy and subsequent frames reuse them. Joint gaps use the solver's row convention
    /// (see [super::ConstraintRow]); reactions use marker axes when stored, the inward X axes of a rod,
    /// the moving frames of revolute-spherical and revolute-translational joints,
    /// and otherwise world axes at the anchors. System steps retain shaft accelerations.
    /// RotationSpeed, Drive::rotation and angular steering report the measured multi-turn angle.
    /// Steering torque uses the updated frame projection. Linear drives use the stored relative coordinate.
    /// A rack actuator is a joint with a signed distance violation and marker-frame forces.
    pub fn output_components(&self) -> Option<Components> {
        let mut out = Components::default();
        let bodies = self.bodies();
        let held = self.current_held_loads();
        let at = held.map_or(bodies, |h| h.bodies());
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
                    // WriteOutput collects ChShaftsCouple objects. The implicit
                    // damper and elastic gear are loads in a ChLoadContainer.
                    // ChShaftsTorsionSpring (TorsionLoad) is a couple.
                    Link::Planetary { .. }
                    | Link::PhasedPlanetary(_)
                    | Link::Torsion { .. }
                    | Link::CompliantGear { .. } => continue,
                    Link::PhasedGear(_) => {
                        let g = train.phased_gear_state(i)?;
                        (g.shafts, g.reactions)
                    }
                    Link::DrivenMotor(_) => {
                        // ChShaftsMotorLoad samples the command at output time.
                        // The train retains the torque applied at step start.
                        let motor = train.driven_motor_state(i)?;
                        (motor.shafts, motor.reactions)
                    }
                    Link::Gear { a, b, ratio } => ([a, b], [ratio * r, -r]),
                    Link::TorsionLoad { a, b, .. } => {
                        let torque = self.shaft_spring_output(i)?;
                        ([a, b], [torque, -torque])
                    }
                    Link::Motor {
                        mode: crate::shaft::MotorMode::Torque,
                        ..
                    } => {
                        // A new command can precede the first or next solve.
                        let motor = train.torque_state(i)?;
                        (motor.shafts, motor.reactions)
                    }
                    Link::Motor { a, b, .. }
                    | Link::Freewheel { a, b, .. }
                    | Link::ControlledClutch { a, b, .. }
                    | Link::Clutch { a, b, .. } => ([a, b], [r, -r]),
                };
                let (first, second) = (self.shaft(a)?, self.shaft(b)?);
                let (id, name) = self.items.output_identity(Identity::Couple(i));
                out.couples.push(CoupleState {
                    id,
                    name,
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
            if matches!(item, Item::MeshLink(_)) {
                continue;
            }
            let (id, name) = self.items.output_identity(Identity::Item(item));
            match item {
                Item::Spring(i) => {
                    let spring = self.spring(i)?;
                    let state = self.spring_state_at(i, at)?;
                    out.tsdas.push(TsdaState {
                        id,
                        name,
                        point1: at[spring.a].point_to_world(spring.local_a),
                        point2: at[spring.b].point_to_world(spring.local_b),
                        length: state.length,
                        velocity: state.velocity,
                        force: state.force,
                    });
                }
                Item::Torsion(i) => {
                    let links = held.map_or(&self.torsion, |h| &h.torsion);
                    let [torque, angle, velocity] = links.get(i)?.state(at)?;
                    out.rsdas.push(RsdaState {
                        id,
                        name,
                        angle,
                        velocity,
                        torque,
                    });
                }
                Item::Joint(i) => {
                    let joint = self.joints.get(i)?;
                    if matches!(joint, Joint::Marker(link) if link.has_clearance_stop()) {
                        gaps[i].truncate(2);
                    }
                    if matches!(joint, Joint::LimitedPrismatic { .. }) {
                        gaps[i].truncate(5);
                    }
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
                            (
                                linear,
                                pos,
                                vel,
                                d.output_load(self.drive_reaction(i).unwrap_or_default()),
                            )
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
                            id,
                            name,
                            pos,
                            vel,
                            load,
                        });
                        continue;
                    }
                    // ChRackPinion uses ChLinkLockLinActuator, a joint. The chassis
                    // marker retains the rack's Y axis and the moving marker points
                    // its X axis back at the chassis. The load acts at each marker.
                    let rack = match joint {
                        Joint::Drive(d) if d.is_rack() => {
                            gaps[i] = vec![d.rack_gap(bodies)?];
                            let force = self.drive_reaction(i).unwrap_or_default();
                            Some([-force * Vec3::Y, force * Vec3::X])
                        }
                        _ => None,
                    };
                    // Projected YAML mates have already transported their
                    // stored marker-2 wrench from the reaction scatter.
                    let projected =
                        self.timestepper_type() == crate::timestepper::Type::EulerImplicitProjected;
                    let local_reactions = match (joint, &reaction) {
                        (Joint::LimitedPrismatic { .. }, _) => self
                            .multipliers
                            .get(i)
                            .and_then(|m| m.of_step())
                            .and_then(|values| joint.limited_prismatic_output(bodies, values)),
                        (Joint::Marker(link), Some(r)) => {
                            link.output_reactions(bodies, &r.multipliers)
                        }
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
                                | Rotation::LockSpherical { marker_a, marker_b }
                                | Rotation::LockRevolute { marker_a, marker_b }
                                | Rotation::UniversalMarkers { marker_a, marker_b },
                            ..
                        } => Some([
                            self.body(a)?.orientation * marker_a,
                            self.body(b)?.orientation * marker_b,
                        ]),
                        _ => None,
                    };
                    // Reaction scatter stores the solver rows but clears the last
                    // step's loads. Rebuild the two wrenches about their own pivots.
                    let loads = match (
                        loads,
                        joint,
                        self.multipliers.get(i).and_then(|m| m.of_step()),
                    ) {
                        (
                            None,
                            Joint::Anchored {
                                rotation: Rotation::UniversalMarkers { .. },
                                ..
                            },
                            Some(&[x, y, z, dot]),
                        ) => Some(
                            joint
                                .universal_marker_loads(bodies, Vec3::new(x, y, z), dot)
                                .ok()?,
                        ),
                        (loads, _, _) => loads,
                    };
                    let connector = match joint {
                        Joint::RevoluteSpherical { .. } | Joint::RevoluteTranslational { .. } => {
                            let values = self.multipliers.get(i).and_then(|v| v.of_step());
                            match values {
                                Some(l) if !l.is_empty() => {
                                    Some(joint.connector_reactions(bodies, l)?)
                                }
                                _ => None,
                            }
                        }
                        _ => None,
                    };
                    let distance = self.pending_distance_output(i);
                    if let Some(sample) = distance {
                        gaps[i][0] = sample.gap;
                    }
                    let part = |k: usize| {
                        if let Some(forces) = rack {
                            return [forces[k], Vec3::ZERO];
                        }
                        if let Some(w) = local_reactions.or(connector) {
                            return [w[k].force, w[k].torque];
                        }
                        if let Some(tension) = distance
                            .map(|sample| sample.tension)
                            .or_else(|| self.distance_reaction(i))
                        {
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
                        id,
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
        // ChOutput reads the wrench stored by the last update. In cached
        // mode use the same law and attachment poses as the next solve,
        // even if the caller changed the preload between frames.
        let mounts = held.map_or(self.bushings.as_slice(), |h| h.bushings());
        for (i, bushing) in mounts.iter().enumerate() {
            let w = bushing.response(at)?.wrench;
            let (id, name) = self.items.output_identity(Identity::Bushing(i));
            out.bushings.push(BushingState {
                id,
                name,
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
