//! ChSystem::WriteOutput (ChSystem.cpp). The database receives one set, without channels or mesh nodes.
use super::{items::Identity, rows::JointRow, Item, System};
use crate::{
    basis::Basis3,
    chrono_io::{output::*, output_database::OutputDatabase},
    joints::{Joint, LockType, Rotation, RowMultipliers},
    math::{Frame, Quat, Vec3, Wrench},
    mbs_yaml::output::body_state,
    shaft::Link,
};

/// ChLinkLockScrew::UpdateState uses a single quaternion component for
/// the axial row. Return its nearest-thread gap and the projection of
/// its angular derivative on the direction free of the two tilt rows.
fn screw_output_terms(q: Quat, travel: f64, lead: f64) -> Option<(f64, f64)> {
    use std::f64::consts::{PI, TAU};

    let pitch = lead / TAU;
    // Match the literal branch threshold and quadrant choices in Chrono.
    #[allow(clippy::approx_constant)]
    let (half, projected) = if q.w.abs() < 0.707 {
        let angle = q.w.acos();
        let half = if q.z < 0. { -angle } else { angle };
        (half, q.z.abs() / (1. - q.w * q.w).sqrt())
    } else {
        let angle = q.z.asin();
        let half = if q.w < 0. { PI - angle } else { angle };
        (half, q.w.abs() / (1. - q.z * q.z).sqrt())
    };
    let mut gap = travel - 2. * pitch * half;
    gap -= lead * (gap / lead).floor();
    let shifted = gap - lead * (gap / lead).ceil();
    if shifted.abs() < gap.abs() {
        gap = shifted;
    }
    gap.is_finite().then_some((gap, -pitch * projected))
}

impl System {
    /// Apply the compact solver's Cq^T multipliers before shifting the moment
    /// to each attachment. The guide is A (marker 2), the moving body B (marker 1).
    fn guide_output(&self, rows: &[JointRow]) -> Option<([Wrench; 2], Vec<f64>)> {
        let i = rows.first()?.joint;
        let joint = self.joints[i];
        let [a, b] = joint.bodies();
        let guide = self.body(a)?.frame();
        let moving = self.body(b)?.frame();
        let (guide_local, moving_local, kind) = match joint {
            Joint::Screw {
                local_a,
                local_b,
                axis_a,
                relative,
                ..
            } => {
                let marker = Basis3::from_axis_z(axis_a, None)?.quaternion();
                (
                    Frame::new(local_a, marker),
                    Frame::new(local_b, relative.normalized().conjugate() * marker),
                    LockType::Revolute,
                )
            }
            Joint::Slide {
                local_a,
                local_b,
                axis_a,
                axis_b,
                plane,
                marker_b: Some(marker),
                ..
            } => {
                let kind = match (plane, axis_b.is_some()) {
                    (false, false) => LockType::PointLine,
                    (true, false) => LockType::PointPlane,
                    (false, true) => LockType::Cylindrical,
                    (true, true) => LockType::PlanePlane,
                };
                let mount = Joint::slide_marker(axis_a, plane, axis_b.is_some())?;
                (
                    Frame::new(local_a, mount),
                    Frame::new(local_b, marker),
                    kind,
                )
            }
            Joint::RevolutePrismatic {
                local_a,
                local_b,
                slide_a,
                hinge_a,
                marker_b: Some(marker),
                ..
            } => {
                let guide = Basis3::from_axis_z(hinge_a, Some(slide_a))?.quaternion();
                (
                    Frame::new(local_a, guide),
                    Frame::new(local_b, marker),
                    LockType::RevolutePrismatic,
                )
            }
            _ => return None,
        };
        let delta = (guide * guide_local).inverse_transform_frame(moving * moving_local);
        let p = delta.position;
        let q = delta.rotation;
        let mut coords = [p.x, p.y, p.z, q.w, q.x, q.y, q.z];
        let screw_projection = if let Joint::Screw { lead, .. } = joint {
            let (gap, projection) = screw_output_terms(q, p.z, lead)?;
            coords[2] = gap;
            Some(projection)
        } else {
            None
        };
        let violations = coords
            .into_iter()
            .zip(kind.lock_mask())
            .filter_map(|(value, active)| active.then_some(value))
            .collect();
        let stored = self.multipliers.get(i);
        let lambda = stored.and_then(RowMultipliers::of_step).unwrap_or_default();
        if lambda.is_empty() {
            return Some(([Wrench::default(); 2], violations));
        }
        if lambda.len() != rows.len() {
            return None;
        }
        let load = |side: usize, body: Frame, local: Frame| {
            if let Some(RowMultipliers::Guide { wrenches, .. }) = stored {
                let Wrench { force, torque } = wrenches[side];
                return local.inverse_transform_wrench(Wrench {
                    force: body.inverse_transform_direction(force),
                    torque: body.inverse_transform_direction(torque),
                });
            }
            // Explicitly scattered multipliers use the current rows.
            let mut sum = [0.; 6];
            for (row, l) in rows.iter().zip(lambda) {
                for (value, coefficient) in sum.iter_mut().zip(row.blocks[side]) {
                    *value += l * coefficient;
                }
            }
            let [x, y, z, rx, ry, rz] = sum;
            local.inverse_transform_wrench(Wrench {
                force: body.inverse_transform_direction(Vec3::new(x, y, z)),
                torque: Vec3::new(rx, ry, rz),
            })
        };
        let mut nut = load(1, moving, moving_local);
        let mut support = load(0, guide, guide_local);
        let projected_moment = match kind {
            LockType::Cylindrical | LockType::PlanePlane | LockType::RevolutePrismatic => Some(0.),
            _ => screw_projection.map(|projection| projection * lambda[4]),
        };
        if let Some(projected) = projected_moment {
            // In guide axes, the two C++ tilt rows are proportional to
            // (w,z,-y) and (-z,w,x). Their cross product n cancels both
            // multipliers. Only a screw has an additional angular term.
            // Keep the compact transverse moments and recover the missing
            // axial couple from the projection onto n.
            let n = Vec3::new(
                q.w * q.y + q.z * q.x,
                q.z * q.y - q.w * q.x,
                q.w * q.w + q.z * q.z,
            );
            // Opposed guide axes lose both transverse projections. Keep
            // the compact loads when the axial couple is indeterminate.
            if n.z <= f64::EPSILON {
                return Some(([nut, support], violations));
            }
            let correction = (projected - n.dot(q.rotate(nut.torque))) / n.z;
            if !correction.is_finite() {
                return None;
            }
            support.torque.z -= correction;
            nut.torque += q.conjugate().rotate(Vec3::Z * correction);
        }
        Some(([nut, support], violations))
    }

    /// Snapshot live components in assembly order. Links, shaft couples and bushings take an object ID
    /// and default name on first use. The hierarchy and subsequent frames reuse them. Joint gaps use the solver's row convention
    /// (see [super::ConstraintRow]); reactions use marker axes when stored, the inward X axes of a rod,
    /// the moving frames of revolute-spherical and revolute-translational joints,
    /// or the guide and moving markers of mounted slides, sliders and screws (with gaps in lock order),
    /// and otherwise world axes at the anchors. Compact spherical and revolute output
    /// transfers the opposite wrench from the first anchor to the second as in ChLinkLock.
    /// System steps retain shaft accelerations.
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
        let mut guides = std::collections::BTreeMap::new();
        let mut gaps = vec![Vec::new(); self.joints.len()];
        if !self.joints.is_empty() {
            let frames = bodies.iter().map(|b| b.frame()).collect::<Vec<_>>();
            let rows = self.joint_rows(&frames, self.time()).ok()?;
            for group in rows.chunk_by(|a, b| a.joint == b.joint) {
                let i = group[0].joint;
                if self.joints[i].reports_guide_output() {
                    let (loads, violations) = self.guide_output(group)?;
                    guides.insert(i, loads);
                    gaps[i] = violations;
                } else {
                    for (k, row) in group.iter().enumerate() {
                        gaps[i].push(self.joints[i].output_row_sign(k) * row.gap);
                    }
                }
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
                        (
                            Joint::Screw { .. }
                            | Joint::Slide { .. }
                            | Joint::RevolutePrismatic { .. },
                            _,
                        ) => guides.remove(&i),
                        (Joint::Prismatic { .. } | Joint::LimitedPrismatic { .. }, _) => {
                            let (loads, violations) = joint.prismatic_output(
                                bodies,
                                self.multipliers.get(i),
                                self.prismatic_reactions(i),
                                self.max_penetration_recovery_speed().is_some(),
                            )?;
                            gaps[i] = violations.to_vec();
                            Some(loads)
                        }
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
                                rotation:
                                    Rotation::UniversalMarkers { .. } | Rotation::Universal { .. },
                                ..
                            },
                            Some(&[x, y, z, dot]),
                        ) => Some(
                            joint
                                .universal_marker_loads(bodies, Vec3::new(x, y, z), dot)
                                .ok()?,
                        ),
                        (
                            None,
                            Joint::Anchored {
                                rotation:
                                    Rotation::Free | Rotation::Hinge { .. } | Rotation::Locked(_),
                                ..
                            },
                            Some(lambda),
                        ) if !lambda.is_empty() => {
                            Some(joint.compact_output_loads(bodies, lambda)?)
                        }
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
