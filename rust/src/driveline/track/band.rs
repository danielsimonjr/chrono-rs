//! ChTrackShoeBand through its JSON forms TrackShoeBandBushing and TrackShoeBandANCF: the shoe
//! description, the pitch, the guide pin contact point, the three contact boxes
//! of AddShoeContact and the tooth arcs and profile points that Construct and
//! ProfilePoints derive from the tooth dimensions. The bending spring of
//! ChTrackAssemblySegmented::TrackBendingFunctor is here too. Lengths are in
//! metres, angles in radians, mass in kg and inertia in kg·m². The tread frame
//! has X along the belt, Y across it and Z up; the tooth arcs lie in its XZ plane.
use super::{
    ancf::{AncfElementType, AncfWeb},
    description::BushingData,
    shoe::{index, material_numbers, positive},
    SprocketProfile, TrackSprocket,
};
use crate::{
    chassis::contact_material,
    line_path::Piece,
    math::{Frame, Quat, Vec3},
    physics::Material,
    vehicle_json::Object,
};
use core::f64::consts::{PI, TAU};

mod chain;
mod contact;
pub use chain::{BandLayout, BandSpec, BandWheel};
pub use contact::{BandContacts, BandFeature, BandHit};

type Point = [f64; 2];

fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}

/// Euclidean length as ChVector2 computes it.
fn length(a: Point) -> f64 {
    (a[0] * a[0] + a[1] * a[1]).sqrt()
}

/// ChVector2::GetNormalized: a vector shorter than the smallest normal number
/// becomes (1, 0).
fn normalized(a: Point) -> Point {
    let l = length(a);
    if l < f64::MIN_POSITIVE {
        [1., 0.]
    } else {
        let s = 1. / l;
        [a[0] * s, a[1] * s]
    }
}

/// Centre of the circle of radius `r` through `a` and `b`, on the side given by
/// `direction`, with the arithmetic of Chrono's CalcCircleCenter. The result is
/// not finite when the chord is longer than the diameter, or when the chord is
/// horizontal.
fn circle_center(a: Point, b: Point, r: f64, direction: f64) -> Point {
    let c = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.];
    let l = length(sub(b, a));
    let d = (r * r - l * l / 4.).sqrt();
    let m_ab = (b[1] - a[1]) / (b[0] - a[0]);
    let m_co = -1. / m_ab;
    let x_offset = d / (1. + m_co * m_co).sqrt();
    let y_offset = m_co * x_offset;
    [c[0] + direction * x_offset, c[1] + direction * y_offset]
}

/// The angle of `p` seen from `center`, in [0, 2π).
fn arc_angle(p: Point, center: Point) -> f64 {
    let a = (p[1] - center[1]).atan2(p[0] - center[0]);
    if a < 0. {
        a + TAU
    } else {
        a
    }
}

/// One concave tooth flank: the arc centre and the angles of its end points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToothArc {
    pub center: [f64; 2],
    /// Smaller of the two end angles, in [0, 2π).
    pub start: f64,
    /// Larger of the two end angles, in [0, 2π).
    pub end: f64,
}

/// The flank arcs of the +X and -X sides of a tooth.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToothArcs {
    pub positive: ToothArc,
    pub negative: ToothArc,
}

/// The flexible web between the treads of a band track.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BandWeb {
    /// `ChTrackShoeBandBushing`: rigid segments joined by a bushing.
    Bushing {
        segments: usize,
        bushing: BushingData,
    },
    /// `ChTrackShoeBandANCF`: a mesh of ANCF shells.
    Ancf(AncfWeb),
}

/// Parameters of a TrackShoeBandBushing or TrackShoeBandANCF: one tread body with a tooth
/// and a guide pin, and the web to the next shoe.
#[derive(Clone, Debug, PartialEq)]
pub struct BandShoe {
    pub belt_width: f64,
    pub shoe_height: f64,
    pub tread_mass: f64,
    pub tread_inertia: Vec3,
    pub tread_length: f64,
    pub tread_thickness: f64,
    pub tooth_tip_length: f64,
    pub tooth_base_length: f64,
    pub tooth_width: f64,
    pub tooth_height: f64,
    pub tooth_arc_radius: f64,
    pub web: BandWeb,
    pub web_mass: f64,
    pub web_inertia: Vec3,
    pub web_length: f64,
    pub web_thickness: f64,
    pub guide_dimensions: Vec3,
    pub guide_offset_x: f64,
    pub pad_material: Material,
    pub body_material: Material,
    pub guide_material: Material,
    pub tooth_material: Material,
}

/// A contact box of the tread body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BandBox {
    pub center: Vec3,
    pub size: Vec3,
}

impl BandShoe {
    pub fn valid(&self) -> bool {
        let vectors = [self.tread_inertia, self.web_inertia, self.guide_dimensions];
        [
            self.belt_width,
            self.shoe_height,
            self.tread_mass,
            self.tread_length,
            self.tread_thickness,
            self.tooth_tip_length,
            self.tooth_base_length,
            self.tooth_width,
            self.tooth_height,
            self.tooth_arc_radius,
            self.web_mass,
            self.web_length,
            self.web_thickness,
        ]
        .into_iter()
        .all(positive)
            && vectors
                .iter()
                .all(|v| [v.x, v.y, v.z].into_iter().all(positive))
            && match &self.web {
                BandWeb::Bushing { segments, bushing } => *segments >= 1 && bushing.valid(),
                BandWeb::Ancf(web) => web.valid() && web.steel_thickness < self.web_thickness,
            }
            && self.guide_offset_x.is_finite()
            && [
                self.pad_material,
                self.body_material,
                self.guide_material,
                self.tooth_material,
            ]
            .iter()
            .all(|m| m.valid())
    }

    /// `GetTemplateName` of ChTrackShoeBandBushing and ChTrackShoeBandANCF.
    pub fn template_name(&self) -> &'static str {
        match self.web {
            BandWeb::Bushing { .. } => "TrackShoeBandBushing",
            BandWeb::Ancf(_) => "TrackShoeBandANCF",
        }
    }

    /// The number of parts of the web along the track: the rigid segments, or 1 for a mesh.
    pub fn web_segments(&self) -> usize {
        match self.web {
            BandWeb::Bushing { segments, .. } => segments,
            BandWeb::Ancf(_) => 1,
        }
    }

    /// The shell mesh of a TrackShoeBandANCF.
    pub fn ancf(&self) -> Option<&AncfWeb> {
        match &self.web {
            BandWeb::Bushing { .. } => None,
            BandWeb::Ancf(web) => Some(web),
        }
    }

    /// Distance between the pins of two shoes (GetPitch) in m.
    pub fn pitch(&self) -> f64 {
        self.tooth_base_length + self.web_length
    }

    /// Mass in kg, principal inertia in kg·m² and length in m of one web segment
    /// (`ChTrackShoeBandBushing::Construct`): the share of the mass and of the length. As in
    /// Chrono, which marks it as an open point, every segment has the inertia of the whole web.
    pub fn web_segment(&self) -> (f64, Vec3, f64) {
        let n = self.web_segments() as f64;
        (self.web_mass / n, self.web_inertia, self.web_length / n)
    }

    /// Centre of the guide pin in the tread frame (GetLateralContactPoint).
    pub fn lateral_contact_point(&self) -> Vec3 {
        Vec3::new(
            self.guide_offset_x,
            0.,
            self.web_thickness / 2. + self.guide_dimensions.z / 2.,
        )
    }

    /// The flank arcs of the tooth, as Construct caches them. `None` when the arc
    /// radius cannot join the base and tip points of a flank, or when a flank is
    /// horizontal.
    pub fn tooth_arcs(&self) -> Option<ToothArcs> {
        let base = |sign: f64| [sign * self.tooth_base_length / 2., self.web_thickness / 2.];
        let tip = |sign: f64| {
            [
                sign * self.tooth_tip_length / 2.,
                self.tooth_height + self.web_thickness / 2.,
            ]
        };
        let arc = |sign: f64| {
            let (b, t) = (base(sign), tip(sign));
            let center = circle_center(b, t, self.tooth_arc_radius, -sign);
            let a = arc_angle(b, center);
            let e = arc_angle(t, center);
            let (start, end) = if a > e { (e, a) } else { (a, e) };
            ToothArc { center, start, end }
        };
        let arcs = ToothArcs {
            positive: arc(1.),
            negative: arc(-1.),
        };
        [arcs.positive, arcs.negative]
            .iter()
            .all(|a| {
                a.center
                    .iter()
                    .chain([&a.start, &a.end])
                    .all(|v| v.is_finite())
            })
            .then_some(arcs)
    }

    /// Points and unit normals of the tooth profile, from the base of the -X flank
    /// over the tip to the base of the +X flank (ProfilePoints): four points on
    /// each arc and the middle of the tip.
    pub fn profile_points(&self) -> Option<(Vec<Point>, Vec<Point>)> {
        let ToothArcs {
            positive, negative, ..
        } = self.tooth_arcs()?;
        let step = 1. / 3.;
        let top = self.tooth_height + self.web_thickness / 2.;
        let (mut points, mut normals) = (Vec::new(), Vec::new());
        let ends = [
            (
                [-self.tooth_base_length / 2., self.web_thickness / 2.],
                [-self.tooth_tip_length / 2., top],
                negative.center,
            ),
            (
                [self.tooth_tip_length / 2., top],
                [self.tooth_base_length / 2., self.web_thickness / 2.],
                positive.center,
            ),
        ];
        for (k, (from, to, center)) in ends.into_iter().enumerate() {
            for i in 0..4 {
                let t = f64::from(i) * step;
                let pc = [
                    from[0] + t * (to[0] - from[0]),
                    from[1] + t * (to[1] - from[1]),
                ];
                let n = normalized(sub(pc, center));
                points.push([
                    center[0] + n[0] * self.tooth_arc_radius,
                    center[1] + n[1] * self.tooth_arc_radius,
                ]);
                normals.push(n);
            }
            if k == 0 {
                points.push([0., top]);
                normals.push([0., 1.]);
            }
        }
        Some((points, normals))
    }

    /// The contact boxes that AddShoeContact adds, in its order: the guide pin, the
    /// main box and the pad.
    pub fn contact_boxes(&self) -> [BandBox; 3] {
        let g = self.guide_dimensions;
        [
            BandBox {
                center: self.lateral_contact_point(),
                size: g,
            },
            BandBox {
                center: Vec3::new(0., 0., 0.),
                size: Vec3::new(self.tooth_base_length, self.belt_width, self.web_thickness),
            },
            BandBox {
                center: Vec3::new(0., 0., (-self.web_thickness - self.tread_thickness) / 2.),
                size: Vec3::new(self.tread_length, self.belt_width, self.tread_thickness),
            },
        ]
    }

    /// The contact box that `ChTrackShoeBandBushing::AddWebContact` adds to a web segment.
    pub fn web_contact_box(&self) -> BandBox {
        let (_, _, length) = self.web_segment();
        BandBox {
            center: Vec3::ZERO,
            size: Vec3::new(length, self.belt_width, self.web_thickness),
        }
    }

    /// The parameters and the derived geometry as numbers: belt width, shoe
    /// height, tread mass, inertia (3), length, thickness, tooth tip length, base
    /// length, width, height and arc radius, web segments, mass, inertia (3),
    /// length and thickness, guide box size (3) and offset, the bushing data (8,
    /// as the assembly list does), the pad, body, guide and tooth materials (4
    /// each), pitch and guide pin point (3). Then the arc flag (1 when the arcs
    /// exist), the two arcs (centre, start, end) and the nine profile points with
    /// their normals as x, y, nx, ny, and the three contact boxes (centre, size);
    /// all zero when the arcs do not exist.
    pub fn to_numbers(&self) -> Vec<f64> {
        let v3 = |v: Vec3| [v.x, v.y, v.z];
        let mut out = vec![
            self.belt_width,
            self.shoe_height,
            self.tread_mass,
            self.tread_inertia.x,
            self.tread_inertia.y,
            self.tread_inertia.z,
            self.tread_length,
            self.tread_thickness,
            self.tooth_tip_length,
            self.tooth_base_length,
            self.tooth_width,
            self.tooth_height,
            self.tooth_arc_radius,
            match self.web {
                BandWeb::Bushing { segments, .. } => segments as f64,
                BandWeb::Ancf(_) => 0.,
            },
            self.web_mass,
            self.web_inertia.x,
            self.web_inertia.y,
            self.web_inertia.z,
            self.web_length,
            self.web_thickness,
        ];
        out.extend(v3(self.guide_dimensions));
        out.push(self.guide_offset_x);
        match &self.web {
            BandWeb::Bushing { bushing, .. } => {
                out.extend(bushing.linear);
                out.extend(bushing.rotational);
                out.extend(bushing.dof.unwrap_or([0.; 4]));
            }
            BandWeb::Ancf(_) => out.extend([0.; 8]),
        }
        for m in [
            &self.pad_material,
            &self.body_material,
            &self.guide_material,
            &self.tooth_material,
        ] {
            out.extend(material_numbers(m));
        }
        out.push(self.pitch());
        out.extend(v3(self.lateral_contact_point()));
        match (self.tooth_arcs(), self.profile_points()) {
            (Some(arcs), Some((points, normals))) => {
                out.push(1.);
                for a in [arcs.positive, arcs.negative] {
                    out.extend([a.center[0], a.center[1], a.start, a.end]);
                }
                for (p, n) in points.iter().zip(&normals) {
                    out.extend([p[0], p[1], n[0], n[1]]);
                }
                for b in self.contact_boxes() {
                    out.extend(v3(b.center));
                    out.extend(v3(b.size));
                }
            }
            _ => out.extend([0.; 1 + 8 + 36 + 18]),
        }
        if let BandWeb::Ancf(web) = &self.web {
            out.extend(web.to_numbers());
        }
        out
    }

    /// Read a Chrono TrackShoeBandBushing or TrackShoeBandANCF description. The
    /// visualisation mesh is not read. The file of an ANCF shoe does not name the element
    /// type: it is the default of the C++ constructor, [AncfElementType::Ancf4] without the
    /// curvature constraint.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse_vehicle(text)?;
        let ancf = match fields.part()? {
            ("TrackShoe", "TrackShoeBandBushing") => false,
            ("TrackShoe", "TrackShoeBandANCF") => true,
            _ => return None,
        };
        let tread = fields.object("Tread")?;
        let web = fields.object("Web")?;
        let guide = fields.object("Guide Pin")?;
        let materials = fields.object("Contact Materials")?;
        let material = |key: &str| contact_material(materials.object(key)?);
        let shoe = Self {
            belt_width: fields.number("Belt Width")?,
            shoe_height: fields.number("Shoe Height")?,
            tread_mass: tread.number("Mass")?,
            tread_inertia: tread.vector("Inertia")?,
            tread_length: tread.number("Length")?,
            tread_thickness: tread.number("Thickness")?,
            tooth_tip_length: tread.number("Tooth Tip Length")?,
            tooth_base_length: tread.number("Tooth Base Length")?,
            tooth_width: tread.number("Tooth Width")?,
            tooth_height: tread.number("Tooth Height")?,
            tooth_arc_radius: tread.number("Tooth Arc Radius")?,
            web: if ancf {
                BandWeb::Ancf(AncfWeb {
                    element: AncfElementType::Ancf4,
                    elements: [
                        index(web.number("Number Elements Length")?)?,
                        index(web.number("Number Elements Width")?)?,
                    ],
                    steel_thickness: web.number("Steel Layer Thickness")?,
                    constrain_curvature: false,
                })
            } else {
                BandWeb::Bushing {
                    segments: index(web.number("Number Segments")?)?,
                    bushing: BushingData::from_object(fields.object("Bushing Data")?)?,
                }
            },
            web_mass: web.number("Mass")?,
            web_inertia: web.vector("Inertia")?,
            web_length: web.number("Length")?,
            web_thickness: web.number("Thickness")?,
            guide_dimensions: guide.vector("Dimensions")?,
            guide_offset_x: guide.number("Offset")?,
            pad_material: material("Pad Material")?,
            body_material: material("Body Material")?,
            guide_material: material("Guide Material")?,
            tooth_material: material("Tooth Material")?,
        };
        shoe.valid().then_some(shoe)
    }
}

/// The torsional spring-damper that models the bending stiffness of a segmented
/// track (ChTrackAssemblySegmented::TrackBendingFunctor):
/// `preload - stiffness * angle - damping * rate`, with the angle wrapped into
/// [-π, π] once.
///
/// Chrono wraps an angle below -π with `2π - angle`, and the next test then
/// subtracts 2π again. The net result is `-angle`: -4 rad becomes +4 rad
/// instead of 2.28 rad. That contradicts the comment of Chrono, which says that
/// the angle is clamped into [-π, π]. This type wraps with `angle + 2π`, as
/// the comment says. An angle above π wraps as in Chrono.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BendingSpring {
    /// Stiffness in N·m/rad.
    pub stiffness: f64,
    /// Damping in N·m·s/rad.
    pub damping: f64,
    /// Torque at zero angle and zero rate in N·m.
    pub preload: f64,
}

impl BendingSpring {
    pub fn valid(&self) -> bool {
        self.stiffness.is_finite()
            && self.stiffness >= 0.
            && self.damping.is_finite()
            && self.damping >= 0.
            && self.preload.is_finite()
    }

    /// Torque in N·m at a relative angle in rad and a rate in rad/s. `None` for
    /// invalid parameters or a non-finite input.
    pub fn torque(&self, angle: f64, rate: f64) -> Option<f64> {
        if !self.valid() || !angle.is_finite() || !rate.is_finite() {
            return None;
        }
        let angle = if angle < -PI {
            angle + TAU
        } else if angle > PI {
            angle - TAU
        } else {
            angle
        };
        Some(self.preload - self.stiffness * angle - self.damping * rate)
    }
}

impl TrackSprocket {
    /// The tooth outline of a band sprocket as in ChSprocketBand::GetProfile: for
    /// each tooth the upper concave arc, the tip segment, the lower concave arc
    /// and the arc along the outer radius, going clockwise from the first tooth on
    /// the +X axis. The three tooth pieces are counterclockwise arcs and the outer
    /// arc is clockwise, because its angles decrease. `None` for the other layouts and
    /// when the tooth does not fit on the gear.
    pub fn band_profile(&self) -> Option<Vec<Piece>> {
        let SprocketProfile::Band {
            outer_radius,
            base_width,
            tip_width,
            tooth_depth,
            arc_radius,
            ..
        } = self.profile
        else {
            return None;
        };
        let entire = TAU / self.teeth as f64;
        let half_base = ((base_width / 2.) / outer_radius).asin();
        let outer_arc = entire - 2. * half_base;
        if outer_arc.is_nan() || outer_arc < 0. {
            return None;
        }
        let unit = |v: [f64; 2]| {
            let l = (v[0] * v[0] + v[1] * v[1]).sqrt();
            if l < f64::MIN_POSITIVE {
                [1., 0.]
            } else {
                let s = 1. / l;
                [v[0] * s, v[1] * s]
            }
        };
        let angle = |p: [f64; 2], c: [f64; 2]| (p[1] - c[1]).atan2(p[0] - c[0]);
        let mid = |a: [f64; 2], b: [f64; 2]| [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
        let at = |x: [f64; 2]| Vec3::new(x[0], x[1], 0.);
        let arc = |c: [f64; 2], radius: f64, a1: f64, a2: f64, ccw: bool| Piece::Arc {
            origin: Frame::new(at(c), Quat::IDENTITY),
            radius,
            angle1: a1,
            angle2: a2,
            counterclockwise: ccw,
        };
        let mut pieces = Vec::new();
        pieces.try_reserve_exact(self.teeth.checked_mul(4)?).ok()?;
        for i in 0..self.teeth {
            let ctr = -(i as f64) * entire;
            let radial = [ctr.cos(), ctr.sin()];
            let perp = [-radial[1], radial[0]];
            let upper = [
                outer_radius * (ctr + half_base).cos(),
                outer_radius * (ctr + half_base).sin(),
            ];
            let lower = [
                outer_radius * (ctr - half_base).cos(),
                outer_radius * (ctr - half_base).sin(),
            ];
            let base_ctr = mid(upper, lower);
            let tip_ctr = [
                base_ctr[0] - tooth_depth * radial[0],
                base_ctr[1] - tooth_depth * radial[1],
            ];
            let tip_upper = [
                tip_ctr[0] + 0.5 * tip_width * perp[0],
                tip_ctr[1] + 0.5 * tip_width * perp[1],
            ];
            let tip_lower = [
                tip_ctr[0] - 0.5 * tip_width * perp[0],
                tip_ctr[1] - 0.5 * tip_width * perp[1],
            ];
            let chord =
                (tooth_depth * tooth_depth + ((base_width - tip_width) / 2.).powi(2)).sqrt();
            let radius_segment = (arc_radius * arc_radius - (chord / 2.).powi(2)).sqrt();
            let chord1 = unit([upper[0] - tip_upper[0], upper[1] - tip_upper[1]]);
            let chord2 = unit([lower[0] - tip_lower[0], lower[1] - tip_lower[1]]);
            let (mid1, mid2) = (mid(upper, tip_upper), mid(lower, tip_lower));
            let upper_ctr = [
                mid1[0] - (-chord1[1]) * radius_segment,
                mid1[1] - chord1[0] * radius_segment,
            ];
            let lower_ctr = [
                mid2[0] + (-chord2[1]) * radius_segment,
                mid2[1] + chord2[0] * radius_segment,
            ];
            let mut upper1 = angle(upper, upper_ctr);
            let mut upper2 = angle(tip_upper, upper_ctr);
            if upper1 < 0. {
                upper1 += TAU;
            }
            while upper2 < upper1 {
                upper2 += TAU;
            }
            let mut lower1 = angle(tip_lower, lower_ctr);
            let mut lower2 = angle(lower, lower_ctr);
            if lower1 < 0. {
                lower1 += TAU;
            }
            while lower2 < lower1 {
                lower2 += TAU;
            }
            let outer1 = ctr - half_base;
            pieces.push(arc(upper_ctr, arc_radius, upper1, upper2, true));
            pieces.push(Piece::Segment {
                start: at(tip_upper),
                end: at(tip_lower),
            });
            pieces.push(arc(lower_ctr, arc_radius, lower1, lower2, true));
            pieces.push(arc(
                [0., 0.],
                outer_radius,
                outer1,
                outer1 - outer_arc,
                false,
            ));
        }
        let finite = pieces.iter().all(|p| match *p {
            Piece::Segment { start, end } => start.is_finite() && end.is_finite(),
            Piece::Arc {
                origin,
                radius,
                angle1,
                angle2,
                ..
            } => {
                origin.position.is_finite()
                    && [radius, angle1, angle2].iter().all(|v| v.is_finite())
            }
        });
        finite.then_some(pieces)
    }
}
