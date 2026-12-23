//! The custom collision callback between a band sprocket and the tread bodies of a band track
//! (SprocketBandContactCB in ChSprocketBand.cpp). Lengths are in metres and angles in radians. The
//! callback works in the XZ plane of the gear: its contacts lie at Y = 0 of the gear frame.
//!
//! The callback measures the height of the tooth tip as the tooth height plus half the *tread*
//! thickness (ChSprocketBand.cpp:261). The tooth arcs, the profile points and the guide pin of
//! ChTrackShoeBand all start at half the *web* thickness, so the compiled tip segment does not
//! join the tooth arcs (1.6 mm on the M113). [BandContacts::contacts] uses the web thickness;
//! [BandContacts::compiled_quirks] selects the compiled height.
use super::{arc_angle, circle_center, BandShoe, Point, ToothArc};
use crate::{
    driveline::track::{SprocketProfile, TrackSprocket},
    geometry::Contact,
    math::{Frame, Vec3},
};
use core::f64::consts::TAU;

/// Default effective radius of a Chrono collision record.
const EFFECTIVE_RADIUS: f64 = 0.1;

/// The parts of the profiles that made a contact, in callback order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BandFeature {
    /// The tooth tip of the belt on the outer circle of the gear.
    Tip,
    /// The +X flank of the belt tooth on the upper arc of the gear tooth.
    ArcPositive,
    /// The -X flank of the belt tooth on the lower arc of the gear tooth.
    ArcNegative,
    /// The guide pin on a side face of the gear, with its own frictionless material.
    GuidePin,
}

/// A geometric contact before NSC or SMC filtering. The sprocket is A and the tread is B.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BandHit {
    pub feature: BandFeature,
    pub contact: Contact,
}

/// The profiles of a gear and of the belt teeth, as the callback caches them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BandContacts {
    /// Use the compiled height of the tooth tip.
    pub compiled_quirks: bool,
    /// Angle between two gear teeth.
    pitch_angle: f64,
    outer_radius: f64,
    gear_arc_radius: f64,
    backlash: f64,
    /// Upper and lower arc of the gear tooth on the +X axis.
    gear: [ToothArc; 2],
    /// The outer circle between the first and the second gear tooth.
    outer: [f64; 2],
    /// Flanks of the belt tooth in the tread frame.
    tread: [ToothArc; 2],
    tread_arc_radius: f64,
    tip_half_width: f64,
    /// Tip height above the tread centre: documented and compiled.
    tip_height: [f64; 2],
    guide_pin: Vec3,
    /// Squared distance of the broad phase.
    reach: f64,
}

fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn at(center: Point, radius: f64, angle: f64) -> Point {
    [
        center[0] + radius * angle.cos(),
        center[1] + radius * angle.sin(),
    ]
}

fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}

/// The angle of a direction in [0, 2π).
fn turn(p: Point) -> f64 {
    arc_angle(p, [0.; 2])
}

impl BandContacts {
    /// The profiles of a band sprocket and a band shoe. `None` for another sprocket layout and
    /// for profiles whose arcs do not exist.
    pub fn new(gear: &TrackSprocket, shoe: &BandShoe) -> Option<Self> {
        let SprocketProfile::Band {
            outer_radius,
            base_width,
            tip_width,
            tooth_depth,
            arc_radius,
            ..
        } = gear.profile
        else {
            return None;
        };
        if !shoe.valid() || gear.teeth < 3 {
            return None;
        }
        let half = ((base_width / 2.) / outer_radius).asin();
        let pitch_angle = TAU / gear.teeth as f64;
        let flank = |side: f64| {
            let (s, c) = (side * half).sin_cos();
            let base = [outer_radius * c, outer_radius * s];
            let tip = [outer_radius * c - tooth_depth, side * 0.5 * tip_width];
            let center = circle_center(base, tip, arc_radius, 1.);
            let (a, b) = (arc_angle(base, center), arc_angle(tip, center));
            ToothArc {
                center,
                start: a.min(b),
                end: a.max(b),
            }
        };
        let arcs = shoe.tooth_arcs()?;
        let web = shoe.web_thickness / 2.;
        let corner = [shoe.tooth_base_length / 2., shoe.tooth_height + web];
        let result = Self {
            compiled_quirks: false,
            pitch_angle,
            outer_radius,
            gear_arc_radius: arc_radius,
            backlash: gear.backlash,
            gear: [flank(1.), flank(-1.)],
            outer: [half, half + (pitch_angle - 2. * half)],
            tread: [arcs.positive, arcs.negative],
            tread_arc_radius: shoe.tooth_arc_radius,
            tip_half_width: shoe.tooth_tip_length / 2.,
            tip_height: [
                shoe.tooth_height + web,
                shoe.tooth_height + shoe.tread_thickness / 2.,
            ],
            guide_pin: shoe.lateral_contact_point(),
            reach: (outer_radius + dot(corner, corner).sqrt()).powi(2),
        };
        let finite = result
            .gear
            .iter()
            .flat_map(|a| [a.center[0], a.center[1], a.start, a.end])
            .chain([result.outer[1], result.reach])
            .all(f64::is_finite);
        (finite && result.outer[1] >= half).then_some(result)
    }

    /// Contacts of the gear at the world frame `gear` with one tread body at `tread`, in the
    /// order of `OnCustomCollision`: the tooth tip, the +X flank, the -X flank, then the guide
    /// pin with `lateral`. `None` for a frame that is not finite or not a unit rotation.
    pub fn contacts(&self, gear: Frame, tread: Frame, lateral: bool) -> Option<Vec<BandHit>> {
        let unit = |f: Frame| {
            f.position.is_finite()
                && f.rotation.is_finite()
                && (f.rotation.norm() - 1.).abs() <= 1e-10
        };
        if !unit(gear) || !unit(tread) {
            return None;
        }
        let mut hits = Vec::new();
        let relative = gear.inverse() * tread;
        let plane = |x: f64, z: f64| {
            let p = relative.transform_point(Vec3::new(x, 0., z));
            [p.x, p.z]
        };
        let center = plane(0., 0.);
        let mut add = |feature, contact: Option<Planar>| {
            if let Some(c) = contact {
                let world = |p: Point| gear.transform_point(Vec3::new(p[0], 0., p[1]));
                hits.push(BandHit {
                    feature,
                    contact: Contact {
                        point_a: world(c.gear),
                        point_b: world(c.tread),
                        normal: gear
                            .rotation
                            .rotate(Vec3::new(c.normal[0], 0., c.normal[1])),
                        depth: c.distance,
                        effective_radius: EFFECTIVE_RADIUS,
                    },
                });
            }
        };
        if dot(center, center) <= self.reach {
            let height = self.tip_height[usize::from(self.compiled_quirks)];
            let tips = [self.tip_half_width, -self.tip_half_width].map(|x| plane(x, height));
            add(BandFeature::Tip, self.tip(tips));
            let alpha = self.pitch_angle * (turn(center) / self.pitch_angle).round();
            let x = sub(plane(1., 0.), center);
            let scale = dot(x, x).sqrt();
            if scale > f64::MIN_POSITIVE {
                let x = [x[0] / scale, x[1] / scale];
                let sides = [BandFeature::ArcPositive, BandFeature::ArcNegative];
                for ((side, g), t) in sides.into_iter().zip(self.gear).zip(self.tread) {
                    let center = plane(t.center[0], t.center[1]);
                    add(side, self.arc(g, alpha, t, center, x));
                }
            }
        }
        if lateral {
            let pin = tread.transform_point(self.guide_pin);
            let local = gear.inverse_transform_point(pin);
            let near = local.x * local.x + local.z * local.z <= self.outer_radius.powi(2);
            if local.y.abs() >= self.backlash && near {
                let axis = gear.rotation.rotate(Vec3::Y);
                let normal = if local.y < 0. { axis } else { -axis };
                let depth = self.backlash - local.y.abs();
                hits.push(BandHit {
                    feature: BandFeature::GuidePin,
                    contact: Contact {
                        point_a: pin - normal * depth,
                        point_b: pin,
                        normal,
                        depth,
                        effective_radius: EFFECTIVE_RADIUS,
                    },
                });
            }
        }
        Some(hits)
    }

    /// CheckTreadTipSprocketTip: the tip segment against the outer circle, where one of its
    /// ends lies between two gear teeth. The part beyond the edge of the gear tooth is cut.
    fn tip(&self, [p, m]: [Point; 2]) -> Option<Planar> {
        let split = |q: Point| {
            let a = turn(q);
            let base = self.pitch_angle * (a / self.pitch_angle).floor();
            let inside = (self.outer[0]..=self.outer[1]).contains(&(a - base));
            (base, inside)
        };
        let ((base_p, in_p), (base_m, in_m)) = (split(p), split(m));
        // Cut the segment from `keep` to `far` at the ray of the angle `edge`.
        let cut = |keep: Point, far: Point, edge: f64| {
            let v = sub(far, keep);
            let (s, c) = edge.sin_cos();
            let t = (s * keep[0] - c * keep[1]) / (c * v[1] - s * v[0]);
            let t = if t.is_nan() { 0. } else { t.clamp(0., 1.) };
            [keep[0] + t * v[0], keep[1] + t * v[1]]
        };
        match (in_p, in_m) {
            (false, false) => None,
            (true, true) => self.segment(p, m),
            (false, true) => self.segment(cut(m, p, self.outer[1] + base_m), m),
            (true, false) => self.segment(cut(p, m, self.outer[0] + base_p), p),
        }
    }

    /// CheckSegmentCircle: the point of the segment nearest to the gear centre, inside the
    /// outer circle.
    fn segment(&self, a: Point, b: Point) -> Option<Planar> {
        let s = sub(b, a);
        let t = (-dot(a, s) / dot(s, s)).clamp(0., 1.);
        let tread = [a[0] + t * s[0], a[1] + t * s[1]];
        let distance = dot(tread, tread).sqrt();
        if !(distance < self.outer_radius && distance > 0.) {
            return None;
        }
        let normal = [tread[0] / distance, tread[1] / distance];
        Some(Planar {
            gear: normal.map(|n| n * self.outer_radius),
            tread,
            normal,
            distance: distance - self.outer_radius,
        })
    }

    /// CheckTreadArcSprocketArc: the gear arc `gear`, turned by `alpha`, against the tooth arc
    /// `tooth` with its centre at `center` and the tread X axis along `x`.
    fn arc(
        &self,
        gear: ToothArc,
        alpha: f64,
        tooth: ToothArc,
        center: Point,
        x: Point,
    ) -> Option<Planar> {
        let (s, c) = alpha.sin_cos();
        let pivot = [
            gear.center[0] * c - gear.center[1] * s,
            gear.center[0] * s + gear.center[1] * c,
        ];
        let (mut start, mut end) = (gear.start + alpha, gear.end + alpha);
        while start > TAU {
            start -= TAU;
            end -= TAU;
        }
        // The ends of the tooth arc in the gear frame.
        let direction = |a: f64| {
            let (s, c) = a.sin_cos();
            turn([c * x[0] - s * x[1], c * x[1] + s * x[0]])
        };
        let first = direction(tooth.start);
        let mut last = direction(tooth.end);
        if last < first {
            last += TAU;
        }
        // The point of the gear arc towards the centre of the tooth arc, or its nearer end.
        let line = sub(center, pivot);
        let mut angle = line[1].atan2(line[0]);
        while angle < start {
            angle += TAU;
        }
        let radius = self.gear_arc_radius;
        let mut point = at(pivot, radius, angle);
        if angle >= end {
            let ends = [start, end].map(|a| at(pivot, radius, a));
            let far = ends.map(|e| {
                let d = sub(point, e);
                dot(d, d)
            });
            point = if far[0] <= far[1] { ends[0] } else { ends[1] };
        }
        let towards = sub(point, center);
        let mut angle = towards[1].atan2(towards[0]) - TAU;
        while angle < first {
            angle += TAU;
        }
        if angle > last {
            return None;
        }
        let gap = dot(towards, towards).sqrt();
        let distance = gap - self.tread_arc_radius;
        if distance >= 0. || gap < f64::MIN_POSITIVE {
            return None;
        }
        Some(Planar {
            gear: point,
            tread: at(center, self.tread_arc_radius, angle),
            normal: [-towards[0] / gap, -towards[1] / gap],
            distance,
        })
    }
}

/// A contact in the XZ plane of the gear.
struct Planar {
    gear: Point,
    tread: Point,
    normal: Point,
    distance: f64,
}
