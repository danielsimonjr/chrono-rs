//! ChSprocketDoublePin gear profile and the custom collision callback between
//! the gear and double-pin connectors (SprocketDoublePinContactCB). Lengths are
//! in metres and angles in radians. The profile lies in the gear XY plane. The
//! callback works in the gear XZ plane, as Chrono does.
//!
//! [DoublePinSprocket::contacts] tests the right concave arc between
//! `p2R` and `p4R`, the mirror of the left arc. Older C++ callbacks used
//! the centre `p3R` as an endpoint. Drop [DoublePinFeature::ArcRight] to
//! reproduce the archived contacts from those builds.
use crate::{
    geometry::Contact,
    line_path::Piece,
    math::{Frame, Quat, Vec3},
};
use core::f64::consts::{FRAC_PI_2, PI, TAU};

mod assembly;
pub use assembly::{
    DoublePinFrames, DoublePinJoint, DoublePinLayout, DoublePinPins, DoublePinSpec,
};

/// Default effective radius of a Chrono collision record.
const EFFECTIVE_RADIUS: f64 = 0.1;

/// The part of the profile that produced a contact, in callback order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DoublePinFeature {
    /// Concave arc at the left of the tooth space.
    ArcLeft,
    /// Concave arc at the right of the tooth space.
    ArcRight,
    /// Flank segment `p1L`-`p2L`.
    SegmentLeft,
    /// Flank segment `p1R`-`p2R`.
    SegmentRight,
    /// Seat segment `p4L`-`p4R`.
    SegmentBottom,
    /// Lateral guide pin of the shoe against the gear side faces.
    GuidePin,
}

/// A geometric contact before NSC or SMC filtering. The sprocket is A and the
/// connector or shoe is B. The guide pin uses its own frictionless material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DoublePinHit {
    pub feature: DoublePinFeature,
    pub contact: Contact,
}

impl DoublePinHit {
    /// True for the lateral guide pin contact.
    pub fn guide(&self) -> bool {
        self.feature == DoublePinFeature::GuidePin
    }
}

/// Topology of a double-pin shoe: one connector body of twice the mass that
/// carries two contact shapes, or two connector bodies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DoublePinTopology {
    OneConnector,
    TwoConnectors,
}

/// Contact geometry of a double-pin shoe, from ChTrackShoeDoublePin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DoublePinShoe {
    pub topology: DoublePinTopology,
    /// Separation of the connectors (GetShoeWidth) in m.
    pub width: f64,
    /// Distance between the connector pins (GetConnectorLength) in m.
    pub connector_length: f64,
    /// Radius of the connector end caps (GetConnectorRadius) in m.
    pub connector_radius: f64,
    /// Centre of the guide pin in the shoe frame (GetLateralContactPoint) in m.
    pub guide_pin: Vec3,
}

impl DoublePinShoe {
    /// The M113 double-pin shoe with one connector (`M113_TrackShoeDoublePin`),
    /// read from the model table ([crate::vehicle_models]).
    pub fn m113() -> Option<Self> {
        let text = crate::vehicle_models::json("M113_TrackShoeDoublePin")?;
        match super::TrackShoe::from_json(&text)? {
            super::TrackShoe::DoublePin(shoe) => Some(shoe.shoe),
            _ => None,
        }
    }

    pub fn valid(&self) -> bool {
        self.width.is_finite()
            && self.width >= 0.
            && self.connector_length.is_finite()
            && self.connector_length > 0.
            && self.connector_radius.is_finite()
            && self.connector_radius > 0.
            && self.guide_pin.is_finite()
    }
}

/// World poses of the bodies that the callback reads. A one-connector shoe
/// uses only `connector_left`, which carries both contact shapes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DoublePinBodies {
    pub shoe: Frame,
    pub connector_left: Frame,
    pub connector_right: Frame,
}

/// Gear of a ChSprocketDoublePin: circular tooth-space arcs with a flat seat.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DoublePinSprocket {
    /// Number of teeth (GetNumTeeth).
    pub teeth: usize,
    /// Radius of the addendum circle (GetOuterRadius) in m.
    pub outer_radius: f64,
    /// Radius of the concave tooth arcs (GetArcRadius) in m.
    pub arc_radius: f64,
    /// Height of the arc centres (GetArcCenterHeight) in m.
    pub arc_center_height: f64,
    /// Offset of the arc centres (GetArcCenterOffset) in m.
    pub arc_center_offset: f64,
    /// Radius of the circle through the shoe pins (GetAssemblyRadius) in m.
    pub assembly_radius: f64,
    /// Play relative to the shoe guide pin (GetLateralBacklash) in m.
    pub backlash: f64,
}

type Point = [f64; 2];

/// Corner points of one tooth in the XY plane, before the tooth rotation.
struct Tooth {
    p0: [Point; 2],
    p1: [Point; 2],
    p2: [Point; 2],
    p3: [Point; 2],
    p4: [Point; 2],
}

/// A division by zero that Chrono turns into a NaN contact.
#[derive(Debug)]
struct Degenerate;

impl DoublePinSprocket {
    /// The M113 ten-tooth sprocket (`M113_SprocketDoublePin`), read from the
    /// model table ([crate::vehicle_models]).
    pub fn m113() -> Option<Self> {
        let text = crate::vehicle_models::json("M113_SprocketDoublePinLeft")?;
        super::TrackSprocket::from_json(&text)?.double_pin()
    }

    pub fn valid(&self) -> bool {
        (3..=4096).contains(&self.teeth)
            && [
                self.outer_radius,
                self.arc_radius,
                self.arc_center_height,
                self.arc_center_offset,
                self.assembly_radius,
            ]
            .iter()
            .all(|&v| v.is_finite() && v > 0.)
            && self.backlash.is_finite()
            && self.backlash >= 0.
            // The tooth-corner arcs have radius W - R and start at radius RT - (W - R).
            && self.arc_center_offset > self.arc_radius
            && self.outer_radius > self.arc_center_offset - self.arc_radius
    }

    /// Angle between consecutive teeth in rad.
    pub fn tooth_angle(&self) -> f64 {
        TAU / self.teeth as f64
    }

    fn tooth(&self) -> Tooth {
        let (rt, r, c, w) = (
            self.outer_radius,
            self.arc_radius,
            self.arc_center_height,
            self.arc_center_offset,
        );
        let d = w - r;
        let (sb, cb) = (self.tooth_angle() / 2.).sin_cos();
        let add = |p: Point, q: Point| [p[0] + q[0], p[1] + q[1]];
        let p0l = [-(rt - d) * sb, (rt - d) * cb];
        let p0r = [(rt - d) * sb, (rt - d) * cb];
        let p1l = add(p0l, [d * cb, d * sb]);
        let p1r = add(p0r, [-d * cb, d * sb]);
        let p2l = add([-c * sb, c * cb], [d * cb, d * sb]);
        let p2r = add([c * sb, c * cb], [-d * cb, d * sb]);
        let p3l = add(p2l, [r * cb, r * sb]);
        let p3r = add(p2r, [-r * cb, r * sb]);
        Tooth {
            p0: [p0l, p0r],
            p1: [p1l, p1r],
            p2: [p2l, p2r],
            p3: [p3l, p3r],
            p4: [add(p3l, [0., -r]), add(p3r, [0., -r])],
        }
    }

    /// The gear outline of ChSprocketDoublePin::GetProfile: seven pieces per
    /// tooth, clockwise, starting at the top tooth. Each tooth is an arc about
    /// `p0L` (clockwise), the flank `p1L`-`p2L`, the left concave arc, the seat,
    /// the right concave arc, the flank `p2R`-`p1R` and an arc about `p0R`
    /// (clockwise). Arcs keep the angles that Chrono stores, without wrapping.
    pub fn profile(&self) -> Option<Vec<Piece>> {
        if !self.valid() {
            return None;
        }
        let (beta, r) = (self.tooth_angle(), self.arc_radius);
        let d = self.arc_center_offset - r;
        let tooth = self.tooth();
        let mut pieces = Vec::with_capacity(7 * self.teeth);
        for i in 0..self.teeth {
            let alpha = -(i as f64) * beta;
            let (s, c) = alpha.sin_cos();
            let at = |p: Point| Vec3::new(c * p[0] - s * p[1], s * p[0] + c * p[1], 0.);
            let arc =
                |center: Point, radius: f64, angle1: f64, angle2: f64, ccw: bool| Piece::Arc {
                    origin: Frame::new(at(center), Quat::IDENTITY),
                    radius,
                    angle1,
                    angle2,
                    counterclockwise: ccw,
                };
            let segment = |a: Point, b: Point| Piece::Segment {
                start: at(a),
                end: at(b),
            };
            pieces.extend([
                arc(
                    tooth.p0[0],
                    d,
                    alpha + FRAC_PI_2 + beta / 2.,
                    alpha + beta / 2.,
                    false,
                ),
                segment(tooth.p1[0], tooth.p2[0]),
                arc(
                    tooth.p3[0],
                    r,
                    alpha + PI + beta / 2.,
                    alpha + 1.5 * PI,
                    true,
                ),
                segment(tooth.p4[0], tooth.p4[1]),
                arc(
                    tooth.p3[1],
                    r,
                    alpha + 1.5 * PI,
                    alpha + TAU - beta / 2.,
                    true,
                ),
                segment(tooth.p2[1], tooth.p1[1]),
                arc(
                    tooth.p0[1],
                    d,
                    alpha + PI - beta / 2.,
                    alpha + FRAC_PI_2 - beta / 2.,
                    false,
                ),
            ]);
        }
        let finite = |p: &Piece| match *p {
            Piece::Segment { start, end } => start.is_finite() && end.is_finite(),
            Piece::Arc { origin, radius, .. } => origin.position.is_finite() && radius.is_finite(),
        };
        pieces.iter().all(finite).then_some(pieces)
    }

    /// Contacts between the gear and one shoe, in the order of Chrono's
    /// SprocketDoublePinContactCB::OnCustomCollision: for each connector shape
    /// the front cap and then the rear cap, each against the left arc, the right
    /// arc, the left flank, the right flank and the seat; then the guide pin when
    /// `lateral` is set. A one-connector shoe tests its single body twice, with
    /// the shapes offset by half the shoe width along the body Y axis, first +Y.
    ///
    /// Every contact penetrates, except a guide pin at exactly the backlash,
    /// which reports zero depth. Returns `None` for an invalid gear, shoe or
    /// pose, or when a connector cap centre lies exactly on a seat or flank
    /// segment, where Chrono divides by zero.
    pub fn contacts(
        &self,
        shoe: &DoublePinShoe,
        gear: Frame,
        bodies: &DoublePinBodies,
        lateral: bool,
    ) -> Option<Vec<DoublePinHit>> {
        self.connector_contacts(shoe, gear, bodies, lateral)
            .map(|(hits, _)| hits)
    }

    /// The index of the first right-connector hit keeps the two body IDs
    /// separate even if only one side touches. The guide belongs to the shoe.
    pub(super) fn connector_contacts(
        &self,
        shoe: &DoublePinShoe,
        gear: Frame,
        bodies: &DoublePinBodies,
        lateral: bool,
    ) -> Option<(Vec<DoublePinHit>, usize)> {
        let unit = |f: Frame| {
            f.position.is_finite()
                && f.rotation.is_finite()
                && (f.rotation.norm() - 1.).abs() <= 1e-10
        };
        let rigid = [gear, bodies.shoe, bodies.connector_left];
        let two = shoe.topology == DoublePinTopology::TwoConnectors;
        if !self.valid()
            || !shoe.valid()
            || !rigid.into_iter().all(unit)
            || (two && !unit(bodies.connector_right))
        {
            return None;
        }
        let mut hits = Vec::new();
        let left = bodies.connector_left;
        let shapes = if two {
            [left, bodies.connector_right]
        } else {
            let offset = |sign: f64| {
                Frame::new(
                    left.position + left.rotation.rotate(Vec3::Y * (sign * shoe.width / 2.)),
                    left.rotation,
                )
            };
            [offset(1.), offset(-1.)]
        };
        self.connector(shoe, gear, shapes[0], &mut hits).ok()?;
        let first_right = hits.len();
        self.connector(shoe, gear, shapes[1], &mut hits).ok()?;
        if lateral {
            let world = bodies.shoe.transform_point(shoe.guide_pin);
            let loc = gear.inverse_transform_point(world);
            if loc.y.abs() >= self.backlash
                && loc.x * loc.x + loc.z * loc.z <= self.outer_radius * self.outer_radius
            {
                let axis = gear.rotation.rotate(Vec3::Y);
                let (depth, normal) = if loc.y < 0. {
                    (self.backlash + loc.y, axis)
                } else {
                    (self.backlash - loc.y, -axis)
                };
                hits.push(DoublePinHit {
                    feature: DoublePinFeature::GuidePin,
                    contact: Contact {
                        normal,
                        point_a: world - normal * depth,
                        point_b: world,
                        depth,
                        effective_radius: EFFECTIVE_RADIUS,
                    },
                });
            }
        }
        let finite = |c: &Contact| {
            [c.normal, c.point_a, c.point_b]
                .iter()
                .all(|v| v.is_finite())
                && c.depth.is_finite()
        };
        hits.iter()
            .all(|h| finite(&h.contact))
            .then_some((hits, first_right))
    }

    /// CheckConnectorSprocket for one contact shape frame in world axes.
    fn connector(
        &self,
        shoe: &DoublePinShoe,
        gear: Frame,
        shape: Frame,
        hits: &mut Vec<DoublePinHit>,
    ) -> Result<(), Degenerate> {
        let loc = gear.inverse_transform_point(shape.position);
        let reach = (shoe.connector_length + 2. * shoe.connector_radius) + self.outer_radius;
        if loc.x * loc.x + loc.z * loc.z > reach * reach {
            return Ok(());
        }
        let beta = self.tooth_angle();
        let alpha = beta * (loc.x.atan2(loc.z) / beta).round();
        let (rt, r, c, w) = (
            self.outer_radius,
            self.arc_radius,
            self.arc_center_height,
            self.arc_center_offset,
        );
        let d = w - r;
        let (sb, cb) = (beta / 2.).sin_cos();
        let y = loc.y;
        let rot = Quat::from_axis_angle(Vec3::Y, alpha);
        // Corner points at the height of the shape centre, left (-1) or right (+1).
        let side = |sign: f64| {
            let p0 = Vec3::new(sign * (rt - d) * sb, y, (rt - d) * cb);
            let p1 = p0 + Vec3::new(-sign * d * cb, 0., d * sb);
            let p2 = Vec3::new(sign * c * sb, y, c * cb) + Vec3::new(-sign * d * cb, 0., d * sb);
            let p3 = p2 + Vec3::new(-sign * r * cb, 0., r * sb);
            let p4 = p3 - Vec3::new(0., 0., r);
            [p1, p2, p3, p4].map(|p| rot.rotate(p))
        };
        let [p1l, p2l, p3l, p4l] = side(-1.);
        let [p1r, p2r, p3r, p4r] = side(1.);
        let cap = |x: f64| gear.inverse_transform_point(shape.transform_point(Vec3::X * x));
        let (cr, gr) = (shoe.connector_radius, self.arc_radius);
        for centre in [
            cap(shoe.connector_length / 2.),
            cap(-shoe.connector_length / 2.),
        ] {
            let arcs = [
                (DoublePinFeature::ArcLeft, p3l, p2l, p4l),
                (DoublePinFeature::ArcRight, p3r, p2r, p4r),
            ];
            let segments = [
                (DoublePinFeature::SegmentLeft, p1l, p2l),
                (DoublePinFeature::SegmentRight, p1r, p2r),
                (DoublePinFeature::SegmentBottom, p4l, p4r),
            ];
            for (feature, ac, a, b) in arcs {
                if let Some(contact) = circle_arc(gear, centre, cr, ac, gr, a, b) {
                    hits.push(DoublePinHit { feature, contact });
                }
            }
            for (feature, a, b) in segments {
                if let Some(contact) = circle_segment(gear, centre, cr, a, b)? {
                    hits.push(DoublePinHit { feature, contact });
                }
            }
        }
        Ok(())
    }
}

/// Circle of radius `cr` at `cc` inside the concave arc about `ac` between `p1`
/// and `p2`, in gear coordinates. The gear and circle surfaces touch at the
/// point of the arc nearest the circle, and the depth is `ar - cr - distance`.
fn circle_arc(
    gear: Frame,
    cc: Vec3,
    cr: f64,
    ac: Vec3,
    ar: f64,
    p1: Vec3,
    p2: Vec3,
) -> Option<Contact> {
    let delta = cc - ac;
    let dist2 = delta.norm_squared();
    let rdiff = ar - cr;
    if dist2 <= rdiff * rdiff {
        return None;
    }
    let (a, b) = (p1 - ac, p2 - ac);
    let axb = a.cross(b);
    if axb.dot(a.cross(delta)) <= 0. || axb.dot(delta.cross(b)) <= 0. {
        return None;
    }
    let dist = dist2.sqrt();
    let normal = -delta / dist;
    Some(Contact {
        normal: gear.rotation.rotate(normal),
        point_a: gear.transform_point(ac - normal * ar),
        point_b: gear.transform_point(cc - normal * cr),
        depth: rdiff - dist,
        effective_radius: EFFECTIVE_RADIUS,
    })
}

/// Circle of radius `cr` at `cc` against the segment `p1`-`p2`, in gear coordinates.
fn circle_segment(
    gear: Frame,
    cc: Vec3,
    cr: f64,
    p1: Vec3,
    p2: Vec3,
) -> Result<Option<Contact>, Degenerate> {
    let s = p2 - p1;
    let ss = s.dot(s);
    if ss == 0. || !ss.is_finite() {
        return Err(Degenerate);
    }
    let t = ((cc - p1).dot(s) / ss).clamp(0., 1.);
    let on_segment = p1 + s * t;
    let delta = cc - on_segment;
    let dist2 = delta.norm_squared();
    if dist2 >= cr * cr {
        return Ok(None);
    }
    if dist2 == 0. {
        return Err(Degenerate);
    }
    let dist = dist2.sqrt();
    let normal = delta / dist;
    Ok(Some(Contact {
        normal: gear.rotation.rotate(normal),
        point_a: gear.transform_point(on_segment),
        point_b: gear.transform_point(cc - normal * cr),
        depth: dist - cr,
        effective_radius: EFFECTIVE_RADIUS,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn segment_division_by_zero_is_rejected() {
        let g = Frame::IDENTITY;
        let (a, b) = (Vec3::ZERO, Vec3::X);
        assert!(circle_segment(g, a, 0.1, a, a).is_err());
        assert!(circle_segment(g, Vec3::new(0.5, 0., 0.), 0.1, a, b).is_err());
        let hit = circle_segment(g, Vec3::new(0.5, 0.05, 0.), 0.1, a, b)
            .unwrap()
            .unwrap();
        assert!((hit.depth + 0.05).abs() < 1e-15);
        assert!(circle_segment(g, Vec3::new(0.5, 0.2, 0.), 0.1, a, b)
            .unwrap()
            .is_none());
    }
}
