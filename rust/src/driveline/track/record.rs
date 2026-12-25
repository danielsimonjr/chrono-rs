//! The descriptive record of an installed track assembly: the part names,
//! frames and component lists that `ChTrackAssembly::Initialize` leaves in the
//! parts (`PopulateComponentList` of the track templates), as a [TrackRecord].
use super::{
    PinLink, RateLaw, Shock, ShockLink, Tensioner, TensionerLink, TrackAssembly,
    TrackAssemblyParts, TrackShoe,
};
use crate::{
    force_functors::ForceFunctor,
    joints::{Joint, Rotation},
    math::{Frame, Quat, Vec3},
    physics::System,
    torque_functors::TorqueFunctor,
    vehicle_core::{
        part_tag,
        record::{
            BodyItem, BushingItem, IdlerRecord, ItemRef, JointItem, PartRecord, ShaftBodyItem,
            ShaftItem, SpringItem, TrackNames, TrackRecord, TrackShoeRecord, TrackSuspensionRecord,
            TrackWheelRecord,
        },
    },
    vehicle_models::tracked::GuidePinType,
};

fn guide_pin(double: bool) -> GuidePinType {
    if double {
        GuidePinType::CentralPin
    } else {
        GuidePinType::LateralPin
    }
}

/// A body named `name` as an item of a component list.
fn body(world: &System, id: usize, name: String) -> Option<BodyItem> {
    let mut item = BodyItem::from_body(world.body(id)?);
    item.name = name;
    Some(item)
}

/// The marker of a joint on each of its bodies.
fn markers(joint: &Joint) -> Option<[Frame; 2]> {
    let Joint::Anchored {
        local_a,
        local_b,
        rotation:
            Rotation::LockRevolute { marker_a, marker_b } | Rotation::LockFixed { marker_a, marker_b },
        ..
    } = *joint
    else {
        return None;
    };
    let frame = |position, rotation| Frame { position, rotation };
    Some([frame(local_a, marker_a), frame(local_b, marker_b)])
}

/// The torque law of a torsional spring or damper about an arm.
fn torque(law: &RateLaw, linear: impl Fn(f64) -> Option<TorqueFunctor>) -> Option<TorqueFunctor> {
    match law {
        RateLaw::Linear(c) => linear(*c),
        RateLaw::Curve(_) => None,
    }
}

struct Builder<'a> {
    world: &'a System,
    parts: &'a TrackAssemblyParts,
    names: &'a TrackNames,
    track: &'a TrackAssembly,
    /// The chassis body.
    chassis: ItemRef,
}

impl Builder<'_> {
    /// `ChLink` between the referenced bodies, with the marker `relative` on
    /// the body `second`.
    fn joint(
        &self,
        name: String,
        index: usize,
        [body1, body2]: [&ItemRef; 2],
        second: usize,
        relative: Frame,
    ) -> Option<JointItem> {
        let joint = self.world.joints.get(index)?;
        let v = joint.violation(self.world.bodies())?;
        Some(JointItem {
            name,
            id: index as i64,
            body1: body1.clone(),
            body2: body2.clone(),
            frame: self.world.body(second)?.frame() * relative,
            relative,
            violations: vec![v.position, v.rotation],
        })
    }

    /// The revolute, or lock, `index` of `body2` on `body1`.
    fn hinge(&self, name: String, index: usize, bodies: [&ItemRef; 2]) -> Option<JointItem> {
        let joint = self.world.joints.get(index)?;
        let second = joint.bodies()[1];
        self.joint(name, index, bodies, second, markers(joint)?[1])
    }

    fn bushing(&self, name: String, id: usize, [a, b]: [&ItemRef; 2]) -> Option<BushingItem> {
        let bushing = self.world.bushing(id)?;
        Some(BushingItem {
            name,
            id: id as i64,
            body1: a.clone(),
            body2: b.clone(),
            stiffness: bushing.stiffness.concat(),
            damping: bushing.damping.concat(),
        })
    }

    /// `ChTrackWheel`: the wheel body and its revolute on `carrier`.
    fn wheel(
        &self,
        name: &str,
        double: bool,
        template: &str,
        [id, joint]: [usize; 2],
        carrier: &ItemRef,
        frame: Frame,
    ) -> Option<TrackWheelRecord> {
        let mut part = PartRecord::new(name, template, part_tag::TRACK_WHEEL)?;
        part.frame = frame;
        let wheel = body(self.world, id, format!("{name}_wheel"))?;
        let bodies = [carrier, &wheel.reference()];
        let c = &mut part.components;
        c.joints = vec![self.hinge(format!("{name}_revolute"), joint, bodies)?];
        c.bodies = vec![wheel];
        Some(TrackWheelRecord {
            part,
            guide_pin: guide_pin(double),
        })
    }

    /// `ChSprocket`: gear, revolute, axle shaft and its coupling to the gear.
    fn sprocket(&self) -> Option<PartRecord> {
        let (a, name) = (self.track, &self.names.sprocket);
        let mut part = PartRecord::new(
            name,
            self.parts.sprocket.template_name(),
            part_tag::SPROCKET,
        )?;
        part.frame = a.sprocket_inertia(self.world)?.transform;
        let gear = body(self.world, a.sprocket, format!("{name}_gear"))?;
        let bodies = [&self.chassis, &gear.reference()];
        let axle = ShaftItem {
            name: format!("{name}_axle"),
            id: 0,
            inertia: a.axle_inertia,
        };
        let c = &mut part.components;
        c.joints = vec![self.hinge(format!("{name}_revolute"), a.sprocket_joint, bodies)?];
        c.bodies = vec![gear];
        c.rotations = vec![ShaftBodyItem {
            name: format!("{name}_axle_to_spindle"),
            id: 0,
            shaft: ItemRef {
                name: axle.name.clone(),
                id: axle.id,
            },
            direction: -Vec3::Y,
        }];
        c.shafts = vec![axle];
        Some(part)
    }

    /// `ChTrackBrake`; its templates fill no component list.
    fn brake(&self) -> Option<PartRecord> {
        let mut part = PartRecord::new(&self.names.brake, self.parts.brake.template_name(), 0)?;
        part.frame = self.track.brake_inertia().transform;
        Some(part)
    }

    /// `ChTranslationalIdler` or `ChDistanceIdler`.
    fn idler(&self) -> Option<IdlerRecord> {
        let (a, name, idler) = (self.track, &self.names.idler, &self.parts.idler);
        let mut part = PartRecord::new(name, idler.template_name(), part_tag::IDLER)?;
        part.frame = a.idler_inertia(self.world)?.transform;
        let carrier = body(self.world, a.carrier, format!("{name}_carrier"))?;
        let own = carrier.reference();
        let bodies = [&self.chassis, &own];
        // The joint frame does not move on the carrier.
        let pose = idler.carrier_pose(Frame::IDENTITY, a.idler_location)?;
        let relative = pose.carrier.inverse() * pose.joint;
        let c = &mut part.components;
        c.bodies = vec![carrier];
        match (&a.tensioner, &idler.tensioner) {
            (
                TensionerLink::Spring(id),
                Tensioner::Spring {
                    free_length,
                    preload,
                    spring: RateLaw::Linear(k),
                    damper: RateLaw::Linear(d),
                    ..
                },
            ) => {
                let name = format!("{}_prismatic", self.names.idler);
                c.joints = vec![self.joint(name, a.idler_joint, bodies, a.carrier, relative)?];
                let law = ForceFunctor::linear_spring_damper(*k, *d, *preload)?;
                c.springs = vec![SpringItem {
                    functor: Some(law.to_json()),
                    rest: *free_length,
                    ..self.tsda(format!("{}_tensioner", self.names.idler), *id, bodies)?
                }];
            }
            (
                &TensionerLink::Actuator {
                    joint,
                    points: [_, point],
                    ..
                },
                Tensioner::Distance { .. },
            ) => {
                let name = format!("{}_carrier_pin", self.names.idler);
                c.joints = vec![self.joint(name, a.idler_joint, bodies, a.carrier, relative)?];
                let last = a.arms.len() - 1;
                let arm = format!("{}_arm", self.names.suspensions.get(last)?);
                let frame = self.world.body(a.carrier)?.frame();
                let position = frame.transform_point(point);
                c.joints.push(JointItem {
                    name: format!("{}_tensioner", self.names.idler),
                    id: joint as i64,
                    body1: body(self.world, a.arms[last], arm)?.reference(),
                    body2: own.clone(),
                    frame: Frame {
                        position,
                        rotation: Quat::IDENTITY,
                    },
                    relative: Frame {
                        position: point,
                        rotation: frame.rotation.conjugate(),
                    },
                    violations: vec![a.tensioner.extension_error(self.world)?],
                });
            }
            _ => return None,
        }
        let wheel = &self.parts.idler_wheel;
        let wheel = self.wheel(
            &self.names.idler_wheel,
            wheel.double,
            wheel.template_name(),
            [a.idler_wheel, a.idler_wheel_joint],
            &own,
            a.idler_wheel_inertia(self.world)?.transform,
        )?;
        Some(IdlerRecord { part, wheel })
    }

    /// The end points of the spring `id`; the caller adds its law.
    fn tsda(&self, name: String, id: usize, [body1, body2]: [&ItemRef; 2]) -> Option<SpringItem> {
        let s = self.world.spring(id)?;
        Some(SpringItem {
            name,
            id: id as i64,
            body1: body1.clone(),
            body2: body2.clone(),
            point1: self.world.body(s.a)?.point_to_world(s.local_a),
            point2: self.world.body(s.b)?.point_to_world(s.local_b),
            ..SpringItem::default()
        })
    }

    /// `ChTranslationalDamperSuspension` or `ChRotationalDamperSuspension`.
    fn suspension(&self, i: usize) -> Option<TrackSuspensionRecord> {
        let a = self.track;
        let name = self.names.suspensions.get(i)?;
        let p = self.parts.suspensions.get(i)?;
        let s = &p.suspension;
        let mut part = PartRecord::new(name, s.template_name(), part_tag::TRACK_SUSPENSION)?;
        part.frame = a.suspension_inertia(self.world, i)?.transform;
        let arm = body(self.world, a.arms[i], format!("{name}_arm"))?;
        let own = arm.reference();
        let bodies = [&self.chassis, &own];
        let c = &mut part.components;
        c.bodies = vec![arm];
        let label = format!("{name}_joint");
        // The reference frame of the torsional elements is that of the joint on the chassis.
        let pin = match a.arm_joints[i] {
            PinLink::Joint(index) => {
                c.joints = vec![self.hinge(label, index, bodies)?];
                markers(self.world.joints.get(index)?)?[0]
            }
            PinLink::Bushing(index) => {
                c.bushings = vec![self.bushing(label, index, bodies)?];
                self.world.bushing(index)?.local_a
            }
        };
        let rsda = |name: String, id: usize, law: TorqueFunctor, rest: f64| {
            Some(SpringItem {
                name,
                id: id as i64,
                body1: self.chassis.clone(),
                body2: own.clone(),
                frame: self.world.body(a.chassis)?.frame() * pin,
                functor: Some(law.to_json()),
                rest,
                ..SpringItem::default()
            })
        };
        let spring = torque(&s.spring, |k| TorqueFunctor::linear_spring(k, s.preload))?;
        let id = a.arm_springs[i];
        c.rotary_springs = vec![rsda(format!("{name}_spring"), id, spring, s.rest_angle)?];
        // The spring link of the port also holds the damper of ChTranslationalDamperSuspension.
        if let (Shock::Translational { .. }, Some(d)) = (&s.shock, s.spring_damper) {
            let law = TorqueFunctor::linear_damper(d)?;
            c.rotary_springs
                .push(rsda(format!("{name}_damper"), id, law, 0.)?);
        }
        let label = format!("{name}_shock");
        match (a.shocks[i], &s.shock) {
            (None, _) => {}
            (Some(ShockLink::Spring(id)), Shock::Translational { law, .. }) => {
                let RateLaw::Linear(d) = law else {
                    return None;
                };
                // ChLinkTSDA::Initialize takes the initial length as the rest length.
                let shock = SpringItem {
                    functor: Some(ForceFunctor::linear_damper(*d)?.to_json()),
                    ..self.tsda(label, id, bodies)?
                };
                let pose = s.arm_pose(Frame::IDENTITY, a.suspension_locations[i])?;
                c.springs = vec![SpringItem {
                    rest: pose.shock_length(),
                    ..shock
                }];
            }
            (Some(ShockLink::Torsion(id)), Shock::Rotational(law)) => {
                let law = torque(law, TorqueFunctor::linear_damper)?;
                c.rotary_springs.push(rsda(label, id, law, 0.)?);
            }
            _ => return None,
        }
        let wheel = self.wheel(
            self.names.road_wheels.get(i)?,
            p.wheel.double,
            p.wheel.template_name(),
            [a.road_wheels[i], a.road_wheel_joints[i]],
            &own,
            a.road_wheel_inertia(self.world, i)?.transform,
        )?;
        Some(TrackSuspensionRecord {
            part,
            wheel,
            has_shock: a.shocks[i].is_some(),
        })
    }

    /// Shoe `i` with its connectors or web segments and, for a band shoe, its
    /// bushings.
    fn shoe(&self, i: usize) -> Option<TrackShoeRecord> {
        let a = self.track;
        let label = |i: usize| self.names.shoe.replace("{}", &i.to_string());
        let name = label(i);
        let shoe = &self.parts.shoe;
        let mut part = PartRecord::new(&name, shoe.template_name(), part_tag::SHOE)?;
        part.frame = a.shoe_inertia(self.world, i)?.transform;
        let connectors = &a.connectors[i];
        let (own, pitch) = match shoe {
            TrackShoe::SinglePin(s) => ("shoe", s.pitch),
            TrackShoe::DoublePin(s) => ("shoe", s.length + s.shoe.connector_length),
            TrackShoe::Band(s) => ("tread", s.tooth_base_length + s.web_length),
        };
        let c = &mut part.components;
        c.bodies
            .push(body(self.world, a.shoes[i], format!("{name}_{own}"))?);
        for (j, &id) in connectors.iter().enumerate() {
            let suffix = match (shoe, connectors.len(), j) {
                (TrackShoe::Band(_), ..) => format!("web_{j}"),
                (_, 1, _) => "connector".to_owned(),
                (_, _, 0) => "connector_L".to_owned(),
                _ => "connector_R".to_owned(),
            };
            c.bodies
                .push(body(self.world, id, format!("{name}_{suffix}"))?);
        }
        if let (TrackShoe::Band(_), PinLink::Bushing(first)) = (shoe, a.pins[i][0]) {
            // The bushings of a band shoe are installed one after the other: from the tread
            // through the web segments to the tread of the next shoe.
            let next = (i + 1) % a.shoes.len();
            let next = body(self.world, a.shoes[next], format!("{}_tread", label(next)))?;
            let chain: Vec<_> = c
                .bodies
                .iter()
                .chain([&next])
                .map(BodyItem::reference)
                .collect();
            for (j, pair) in chain.windows(2).enumerate() {
                let label = format!("{name}_bushing_{j}");
                c.bushings
                    .push(self.bushing(label, first + j, [&pair[1], &pair[0]])?);
            }
        }
        Some(TrackShoeRecord {
            part,
            guide_pin: guide_pin(self.parts.idler_wheel.double),
            pitch,
        })
    }
}

impl TrackAssembly {
    /// The record of this assembly, built from `parts` in `world`, at the
    /// current state: part frames, bodies, joints with their violations,
    /// springs, axle shaft and band bushings, named as `Initialize` of the C++
    /// classes names them after `names`. An identifier is that of the body, or
    /// the index of the joint, spring, torsion spring or bushing in `world`. A
    /// joint has two violations, the norms of its position (m) and rotation
    /// rows ([Joint::violation]), the actuator of a distance idler one, the
    /// error of its distance in m; the frame of the actuator is the point on
    /// the carrier with world axes, as after the C++ `Initialize`.
    ///
    /// A pin shoe lists its bodies only, as in C++. The C++ band shoe lists
    /// nothing unless its output was enabled before `Initialize`
    /// (`ChTrackShoeBandBushing.cpp:209`); this record always has its bodies
    /// and bushings.
    ///
    /// `None` for a missing name or a name above
    /// [MAX_NAME](crate::vehicle_core::record::MAX_NAME) bytes.
    pub fn record(
        &self,
        world: &System,
        parts: &TrackAssemblyParts,
        names: &TrackNames,
    ) -> Option<TrackRecord> {
        let chassis = body(world, self.chassis, names.chassis_body.clone())?;
        let builder = Builder {
            world,
            parts,
            names,
            track: self,
            chassis: chassis.reference(),
        };
        let mut part =
            PartRecord::new(&names.assembly, parts.description.chain.template_name(), 0)?;
        part.frame = self.inertia(world, false)?.transform;
        let rollers = parts.rollers.iter().enumerate().map(|(i, p)| {
            builder.wheel(
                names.rollers.get(i)?,
                p.double,
                p.template_name(),
                [self.rollers[i], self.roller_joints[i]],
                &builder.chassis,
                self.roller_inertia(world, i)?.transform,
            )
        });
        Some(TrackRecord {
            part,
            sprocket: builder.sprocket()?,
            brake: builder.brake()?,
            idler: builder.idler()?,
            suspensions: (0..self.arms.len())
                .map(|i| builder.suspension(i))
                .collect::<Option<_>>()?,
            rollers: rollers.collect::<Option<_>>()?,
            shoes: (0..self.shoes.len())
                .map(|i| builder.shoe(i))
                .collect::<Option<_>>()?,
        })
    }
}
