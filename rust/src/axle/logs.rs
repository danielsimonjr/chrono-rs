//! What the logging methods of the ChSuspension templates report: LogConstraintViolations over the joints that each
//! installed [Axle] names, and LogHardpointLocations over the points of the data file.
use std::borrow::Cow;

use crate::{
    axle::{
        AxleGuidance, ControlArm, Element, GuidanceSpec, LeafElement, LeafSpec, PanhardSupport,
        Template,
    },
    joints::JointViolation,
    math::Vec3,
    physics::System,
    wheeled::{Axle, SuspensionSpec},
};

/// One line of LogConstraintViolations.
#[derive(Clone, Debug, PartialEq)]
pub struct NamedViolation {
    /// The label of the C++ log, or the name in the file of a generic suspension.
    pub name: Cow<'static, str>,
    /// The joint ID in [System::joints].
    pub joint: usize,
    pub violation: JointViolation,
}

impl Axle {
    /// The joints that LogConstraintViolations reports for one side (0 left, 1 right) under their C++ labels. Joints
    /// shared by the two sides (the guide of an axle tube, the drag link) appear on both, as in the log. The C++
    /// templates log a subset of these; here every template also names its spindle hinge and every leaf, link and
    /// guide joint. None for another side. A joint replaced by a bushing holds no constraint and is left out. The
    /// joints and distance constraints of a generic suspension have the names of its data file.
    pub fn named_joints(&self, side: usize) -> Option<Vec<(Cow<'static, str>, usize)>> {
        let mut out: Vec<_> = self
            .template_joints(side)?
            .into_iter()
            .map(|(n, id)| (Cow::Borrowed(n), id))
            .collect();
        if let Self::Generic(a) = self {
            let lists = [
                (&a.joint_names, &a.joints),
                (&a.distance_names, &a.distances),
            ];
            for (names, ids) in lists {
                for ((name, own), &id) in names.iter().zip(ids) {
                    if !name.is_empty() && (*own == side || *own == 2) {
                        out.push((Cow::Owned(name.clone()), id));
                    }
                }
            }
        }
        Some(out)
    }

    fn template_joints(&self, side: usize) -> Option<Vec<(&'static str, usize)>> {
        (side < 2).then_some(())?;
        let mut out = vec![("Spindle revolute", self.hubs()[side])];
        let toe = |out: &mut Vec<_>, bar: &Option<super::ToeBar>| {
            if let Some(t) = bar {
                out.extend([
                    ("Kingpin revolute", t.kingpins[side]),
                    ("Tierod spherical", t.tierod_ball),
                    ("Draglink spherical", t.draglink_ball),
                    ("Tierod universal", t.tierod_universal),
                    ("Draglink universal", t.draglink_knuckle),
                ]);
            }
        };
        match self {
            Self::Rigid(a) => out.extend(a.pin.map(|id| ("Axle pin revolute", id))),
            Self::Leaf(a) => {
                out.push(("Axle tube prismatic", a.guide));
                toe(&mut out, &a.steering);
            }
            Self::Sae(a) => {
                toe(&mut out, &a.base.steering);
                let s = &a.sides[side];
                let named = [
                    ("Shackle revolute", s.shackle_hinge),
                    ("Front leaf spherical", Some(s.balls[0])),
                    ("Rear leaf spherical", Some(s.balls[1])),
                    ("Clamp A revolute", s.clamp_hinges[0]),
                    ("Clamp B revolute", s.clamp_hinges[1]),
                    ("Front leaf revolute", s.leaf_hinges[0]),
                    ("Rear leaf revolute", s.leaf_hinges[1]),
                ];
                // A joint with bushing data has no constraint violation to log.
                out.extend(named.into_iter().filter_map(|(name, id)| Some((name, id?))));
            }
            Self::Guided(a) => {
                toe(&mut out, &a.base.steering);
                match a.guidance {
                    AxleGuidance::DeDion(d) => out.extend([
                        ("Axle tube spherical", a.base.guide),
                        ("Watt center revolute", d.pivot),
                        ("Watt link center spherical", d.center_balls[side]),
                        ("Watt link chassis spherical", d.chassis_balls[side]),
                    ]),
                    AxleGuidance::Panhard(p) => {
                        let name = match p.bar {
                            Some(_) => "Axle tube prismatic",
                            None => "Axle tube spherical",
                        };
                        out.extend([
                            (name, a.base.guide),
                            ("Panhard rod chassis spherical", p.balls[0]),
                            ("Panhard rod axle spherical", p.balls[1]),
                        ]);
                        if let Some(bar) = p.bar {
                            out.extend([
                                ("Antiroll chassis revolute", bar.hinges[0]),
                                ("Antiroll arms revolute", bar.hinges[1]),
                                ("Antiroll point-plane", bar.slides[side]),
                            ]);
                        }
                    }
                }
            }
            Self::Truck(a) => {
                out.extend([
                    ("Triangle revolute", a.triangle_hinge),
                    ("Triangle spherical", a.triangle_ball),
                    ("Link spherical", a.balls[side]),
                    ("Link universal", a.universals[side]),
                ]);
                if let Some(s) = a.steering {
                    out.extend([
                        ("Kingpin revolute", s.kingpins[side]),
                        ("Tierod knuckle spherical", s.knuckle_balls[side]),
                        ("Tierod bell crank spherical", s.bell_balls[side]),
                        ("Bell Crank revolute", s.bell_hinge),
                        ("Draglink spherical", s.draglink_ball),
                        ("Draglink universal", s.draglink_universal),
                    ]);
                }
            }
            Self::Solid(a) => out.extend([
                ("Kingpin revolute", a.kingpins[side]),
                ("Bell Crank revolute", a.bell_hinge),
                ("UL spherical", a.balls[side][0]),
                ("LL spherical", a.balls[side][1]),
                ("Tierod spherical", a.tierod_ball),
                ("Draglink spherical", a.draglink_ball),
                ("UL universal", a.universals[side][0]),
                ("LL universal", a.universals[side][1]),
                ("Tierod universal", a.tierod_universal),
                ("Draglink universal", a.draglink_universal),
                ("Bell Crank point-plane", a.bell_plane),
                ("Trackbar axle spherical", a.trackbar_balls[0]),
                ("Trackbar chassis spherical", a.trackbar_balls[1]),
            ]),
            Self::Generic(a) if a.template == Template::HendricksonPrimaxx => {
                // The five joints of each side, in the order of the PRIMAXX reader.
                let names = [
                    "Kingpin revolute",
                    "Torquerod spherical",
                    "Lowerbeam spherical",
                    "Torquerod revolute",
                    "Lowerbeam revolute",
                ];
                // Tie rod bodies add a spherical and a universal joint to each side when they are not bushings.
                let per_side = a.joints.len() / 2;
                let joints = a.joints.get(per_side * side..per_side * (side + 1))?;
                // LogConstraintViolations prints the lower beam revolute before the torque rod revolute.
                out.extend([0, 1, 2, 4, 3].map(|i| (names[i], joints[i])));
                if per_side == 7 {
                    out.extend([
                        ("Tierod spherical", joints[5]),
                        ("Tierod universal", joints[6]),
                    ]);
                }
                out.extend(a.distances.get(side).map(|&id| ("Tierod distance", id)));
            }
            Self::Generic(_) => {}
            Self::Double(a) => {
                let hinges = a.hinges[side];
                out.extend(hinges[1].map(|id| ("LCA revolute", id)));
                out.extend(hinges[0].map(|id| ("UCA revolute", id)));
                out.extend([
                    ("UCA spherical", a.balls[side][0]),
                    ("LCA spherical", a.balls[side][1]),
                ]);
                out.extend(a.tierods[side].map(|id| ("Tierod distance", id)));
                if let Some(links) = a.links {
                    out.extend(links[side].ball.map(|id| ("Tierod spherical", id)));
                    out.extend(links[side].universal.map(|id| ("Tierod universal", id)));
                }
            }
            Self::Reduced(a) => out.extend(
                [
                    "UCA front distance",
                    "UCA back distance",
                    "LCA front distance",
                    "LCA back distance",
                    "Tierod distance",
                ]
                .into_iter()
                .zip(a.rods[side]),
            ),
            Self::Strut(a) => {
                out.extend(a.hinges[side].map(|id| ("LCA revolute", id)));
                out.extend([
                    ("LCA spherical", a.balls[side]),
                    ("Strut universal", a.universals[side]),
                    ("Strut cylindrical", a.cylinders[side]),
                ]);
                out.extend(a.tierods[side].map(|id| ("Tierod distance", id)));
                if let Some(links) = a.links {
                    out.extend(links[side].ball.map(|id| ("Tierod spherical", id)));
                    out.extend(links[side].universal.map(|id| ("Tierod universal", id)));
                }
            }
            Self::Multi(a) => {
                out.extend([
                    ("Upper arm revolute", a.hinges[side]),
                    ("Upper arm spherical", a.balls[side][0]),
                    ("Lateral-Upright spherical", a.balls[side][1]),
                    ("TL-Upright spherical", a.balls[side][2]),
                    ("Lateral-Chassis universal", a.universals[side][0]),
                    ("TL-Chassis universal", a.universals[side][1]),
                ]);
                out.extend(a.tierods[side].map(|id| ("Tierod distance", id)));
                if let Some(links) = a.links {
                    out.extend(links[side].ball.map(|id| ("Tierod spherical", id)));
                    out.extend(links[side].universal.map(|id| ("Tierod universal", id)));
                }
            }
            Self::Three(a) => {
                let names = [
                    "Arm spherical",
                    "Upper spherical",
                    "Lower spherical",
                    "Upper universal",
                    "Lower universal",
                ];
                let ids = [
                    a.balls[side][0],
                    a.balls[side][1],
                    a.balls[side][2],
                    a.universals[side][0],
                    a.universals[side][1],
                ];
                out.extend(
                    names
                        .into_iter()
                        .zip(ids)
                        .filter_map(|(name, id)| Some((name, id?))),
                );
            }
            Self::Semi(a) => out.extend(a.hinges[side].map(|id| ("LCA revolute", id))),
            Self::Single(a) => {
                out.extend(a.hinges[side].map(|id| ("LCA revolute", id)));
                out.push(("UCA revolute", a.kingpins[side]));
                out.extend(a.tierods[side].map(|id| ("Tierod distance", id)));
                if let Some(links) = a.links {
                    out.extend(links[side].ball.map(|id| ("Tierod spherical", id)));
                    out.extend(links[side].universal.map(|id| ("Tierod universal", id)));
                }
            }
        }
        Some(out)
    }

    /// LogConstraintViolations of one side at the current poses (see [Self::named_joints] and [JointViolation]).
    pub fn constraint_violations(
        &self,
        world: &System,
        side: usize,
    ) -> Option<Vec<NamedViolation>> {
        self.named_joints(side)?
            .into_iter()
            .map(|(name, joint)| {
                Some(NamedViolation {
                    name,
                    joint,
                    violation: world.joints.get(joint)?.violation(world.bodies())?,
                })
            })
            .collect()
    }
}

fn leaf(names: [&'static str; 2], e: &LeafElement) -> [(&'static str, Vec3); 2] {
    [(names[0], e.axle), (names[1], e.chassis)]
}

/// The points of ChLeafspringAxle, and with a toe bar those of ChToeBarLeafspringAxle, which are also the first points
/// of the axles that replace the guide of the tube.
fn tube_points(s: &LeafSpec) -> Vec<(&'static str, Vec3)> {
    let mut points = leaf(["SHOCK_A", "SHOCK_C"], &s.shock).to_vec();
    if let Some(t) = &s.steering {
        points.extend([
            ("KNUCKLE_L", t.lower),
            ("KNUCKLE_U", t.upper),
            ("KNUCKLE_DRL", t.drag_knuckle),
        ]);
    }
    points.extend(leaf(["SPRING_A", "SPRING_C"], &s.spring));
    if let Some(t) = &s.steering {
        points.push(("TIEROD_K", t.tierod_knuckle));
    }
    points.push(("SPINDLE", s.spindle.com));
    if let Some(t) = &s.steering {
        points.extend([
            ("KNUCKLE_CM", t.knuckle.com),
            ("DRAGLINK_C", t.drag_chassis),
        ]);
    }
    points
}

impl SuspensionSpec {
    /// LogHardpointLocations: the left hardpoints of the data file by their PointId names, `offset` (in the output
    /// unit) plus the point, in metres or inches. None for a template that the port gives no points: the rigid,
    /// generic, De Dion, push-pipe, SAE leaf spring and reduced suspensions.
    ///
    /// Three name tables of the C++ do not match their PointId, so that the log prints wrong names; the names here are
    /// those of PointId. ChThreeLinkIRS prints the first nine points under the names of the semi-trailing arm and
    /// reads past the end of its table for the other five. ChSolidAxle has a name TIEROD_C without a point and none
    /// for the bell crank and the drag link: its names are off from the eleventh point and it reads past the end of
    /// its table for the last three (ChSolidAxle.cpp, m_pointNames). ChToeBarLeafspringAxle and
    /// ChToeBarRigidPanhardAxle have TIEROD_C before TIEROD_K and none for DRAGLINK_C: the points from the eighth to
    /// the drag link print under the name of their predecessor.
    pub fn hardpoint_locations(
        &self,
        offset: Vec3,
        inches: bool,
    ) -> Option<Vec<(&'static str, Vec3)>> {
        let pair =
            |names: [&'static str; 2], e: &Element| [(names[0], e.chassis), (names[1], e.arm)];
        let lower = |a: &ControlArm| {
            [
                ("LCA_F", a.points.front),
                ("LCA_B", a.points.back),
                ("LCA_U", a.points.upright),
                ("LCA_CM", a.com),
            ]
        };
        let mut points = Vec::new();
        match self {
            Self::Leaf(s) => points = tube_points(s),
            Self::Guided(s) => {
                let GuidanceSpec::Panhard(p) = &s.guidance else {
                    return None;
                };
                let PanhardSupport::Planar { chassis, axle, .. } = p.support else {
                    return None;
                };
                points = tube_points(&s.base);
                points.extend([
                    ("PANHARD_A", p.axle),
                    ("PANHARD_C", p.chassis),
                    ("ANTIROLL_A", axle),
                    ("ANTIROLL_C", chassis),
                ]);
            }
            Self::Solid(s) => {
                points.extend(leaf(["SHOCK_A", "SHOCK_C"], &s.shock));
                points.extend([
                    ("KNUCKLE_L", s.kingpin[0]),
                    ("KNUCKLE_U", s.kingpin[1]),
                    ("LL_A", s.lower.axle),
                    ("LL_C", s.lower.chassis),
                    ("UL_A", s.upper.axle),
                    ("UL_C", s.upper.chassis),
                ]);
                points.extend(leaf(["SPRING_A", "SPRING_C"], &s.spring));
                points.extend([
                    ("TIEROD_K", s.tierod_knuckle),
                    ("SPINDLE", s.spindle.com),
                    ("KNUCKLE_CM", s.knuckle.com),
                    ("LL_CM", s.lower.body.com),
                    ("UL_CM", s.upper.body.com),
                    ("BELLCRANK_TIEROD", s.bell_tierod),
                    ("BELLCRANK_AXLE", s.bell_axle),
                    ("BELLCRANK_DRAGLINK", s.bell_draglink),
                    ("DRAGLINK_C", s.draglink_chassis),
                    ("TRACKBAR_A", s.trackbar_axle),
                    ("TRACKBAR_C", s.trackbar_chassis),
                ]);
            }
            Self::Double(s) => {
                points.extend([("SPINDLE", s.spindle.com), ("UPRIGHT", s.upright.com)]);
                points.extend([
                    ("UCA_F", s.upper.points.front),
                    ("UCA_B", s.upper.points.back),
                    ("UCA_U", s.upper.points.upright),
                    ("UCA_CM", s.upper.com),
                ]);
                points.extend(lower(&s.lower));
                points.extend(pair(["SHOCK_C", "SHOCK_A"], &s.shock));
                points.extend(pair(["SPRING_C", "SPRING_A"], &s.spring));
                points.extend([("TIEROD_C", s.tierod[0]), ("TIEROD_U", s.tierod[1])]);
            }
            Self::Strut(s) => {
                points.extend([("SPINDLE", s.spindle.com), ("UPRIGHT", s.upright.com)]);
                points.extend(lower(&s.lower));
                points.extend([
                    ("SHOCK_C", s.shock.chassis),
                    ("SHOCK_U", s.shock.upright),
                    ("SPRING_C", s.spring.chassis),
                    ("SPRING_U", s.spring.upright),
                    ("TIEROD_C", s.tierod[0]),
                    ("TIEROD_U", s.tierod[1]),
                ]);
            }
            Self::Truck(s) => {
                points.extend(leaf(["SHOCK_A", "SHOCK_C"], &s.shock));
                points.extend(leaf(["SPRING_A", "SPRING_C"], &s.spring));
                points.extend([
                    ("SPINDLE", s.spindle.com),
                    ("TRIANGLE_A", s.triangle.axle),
                    ("TRIANGLE_C", s.triangle.chassis),
                    ("LINK_A", s.link.axle),
                    ("LINK_C", s.link.chassis),
                ]);
                if let Some(t) = &s.steering {
                    points.extend([
                        ("BELLCRANK_A", t.bell_axle),
                        ("BELLCRANK_D", t.draglink_bell),
                        ("BELLCRANK_T", t.bell_tierod),
                        ("DRAGLINK_S", t.draglink_steering),
                        ("KNUCKLE_L", t.kingpin[0]),
                        ("KNUCKLE_U", t.kingpin[1]),
                        ("KNUCKLE_T", t.knuckle_tierod),
                        ("KNUCKLE_CM", t.knuckle_com),
                    ]);
                }
            }
            Self::Multi(s) => {
                points.extend([
                    ("SPINDLE", s.spindle.com),
                    ("UPRIGHT", s.upright.com),
                    ("UA_F", s.upper.points.front),
                    ("UA_B", s.upper.points.back),
                    ("UA_U", s.upper.points.upright),
                    ("UA_CM", s.upper.com),
                    ("LAT_C", s.lateral.chassis),
                    ("LAT_U", s.lateral.upright),
                    ("LAT_CM", s.lateral.com),
                    ("TL_C", s.trailing.chassis),
                    ("TL_U", s.trailing.upright),
                    ("TL_CM", s.trailing.com),
                ]);
                points.extend(pair(["SHOCK_C", "SHOCK_L"], &s.shock));
                points.extend(pair(["SPRING_C", "SPRING_L"], &s.spring));
                points.extend([("TIEROD_C", s.tierod[0]), ("TIEROD_U", s.tierod[1])]);
            }
            Self::Semi(s) => {
                points.extend([
                    ("SPINDLE", s.spindle.com),
                    ("TA_CM", s.arm.com),
                    ("TA_O", s.arm.outer),
                    ("TA_I", s.arm.inner),
                    ("TA_S", s.arm.spindle),
                ]);
                points.extend(pair(["SHOCK_C", "SHOCK_A"], &s.shock));
                points.extend(pair(["SPRING_C", "SPRING_A"], &s.spring));
            }
            Self::Single(s) => {
                points.extend([
                    ("SPINDLE", s.spindle.com),
                    ("UPRIGHT", s.upright.com),
                    ("CA_C", s.arm.chassis),
                    ("CA_U", s.arm.upright),
                    ("CA_CM", s.arm.com),
                ]);
                points.extend(pair(["STRUT_C", "STRUT_A"], &s.shock));
                points.extend([("TIEROD_C", s.tierod[0]), ("TIEROD_U", s.tierod[1])]);
            }
            Self::Three(s) => {
                points.extend([
                    ("SPINDLE", s.spindle.com),
                    ("TA_CM", s.arm.com),
                    ("UL_CM", s.upper.com),
                    ("LL_CM", s.lower.com),
                    ("TA_C", s.arm.chassis),
                    ("TA_S", s.arm.spindle),
                    ("UL_C", s.upper.chassis),
                    ("UL_A", s.upper.arm),
                    ("LL_C", s.lower.chassis),
                    ("LL_A", s.lower.arm),
                ]);
                points.extend(pair(["SHOCK_C", "SHOCK_A"], &s.shock));
                points.extend(pair(["SPRING_C", "SPRING_A"], &s.spring));
            }
            _ => return None,
        }
        let unit = if inches { 1. / 0.0254 } else { 1. };
        for (_, p) in &mut points {
            *p = offset + unit * *p;
        }
        points.iter().all(|(_, p)| p.is_finite()).then_some(points)
    }
}
