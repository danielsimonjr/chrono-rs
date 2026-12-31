//! Initial chain geometry following ChTrackAssemblySinglePin::Assemble.
//! All coordinates are chassis-local in metres. The track lies in the
//! sprocket XZ plane. This step does not solve for tension or move the idler.
use super::{SinglePinShoe, SprocketProfile, TrackSprocket};
use crate::geometry::Contact;
use crate::math::{camber_atan2, cardan_asin, turn_sin_cos, Frame, Quat, Vec3};
use crate::mbd_matrix::Matrix33;
use core::f64::consts::{PI, TAU};

const TEETH: usize = 10;
const OUTER: f64 = 0.2605;
const CENTERS: f64 = 0.3;
const ARC: f64 = 0.089;
const CYLINDER: f64 = 0.015;
const ENVELOPE: f64 = 0.005;

#[derive(Clone, Debug, PartialEq)]
pub struct SinglePinSpec {
    pub sprocket: Vec3,
    pub idler: Vec3,
    pub road_wheels: Vec<Vec3>,
    /// Pin-circle assembly radius, independent of the gear tooth profile.
    pub sprocket_radius: f64,
    pub idler_radius: f64,
    pub wheel_radius: f64,
    pub pitch: f64,
    pub height: f64,
    pub count: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SinglePinLayout {
    /// True when the sprocket is in front of the idler.
    pub ccw: bool,
    /// Shoe centers and rotations in assembly order.
    pub shoes: Vec<Frame>,
    /// Incoming pin of each shoe, followed by the last outgoing pin.
    pub pins: Vec<Vec3>,
    /// Extra length needed at the start of the closing run. If positive,
    /// Chrono lays the remaining shoes horizontally, leaving an open chain.
    pub missing_distance: f64,
}

impl SinglePinLayout {
    /// End-to-start pin separation after laying out all the shoes.
    pub fn closure_error(&self) -> f64 {
        self.pins
            .first()
            .zip(self.pins.last())
            .map_or(0., |(a, b)| (*a - *b).norm())
    }
}

struct Chain {
    layout: SinglePinLayout,
    pin: Vec3,
    stride: f64,
    remaining: usize,
}

impl Chain {
    fn add(&mut self, angle: f64) -> Option<()> {
        self.remaining = self.remaining.checked_sub(1)?;
        // The next pin starts at this endpoint. Even a one-ulp change in the
        // top run's pitch or half angle affects many joints in the moving rig.
        let (sin, cos) = turn_sin_cos(angle);
        let end = self.pin + Vec3::new(cos, 0., -sin) * self.stride;
        let center = (self.pin + end) * 0.5;
        if !center.is_finite()
            || center == self.pin
            || center == end
            || ((end - self.pin).norm() - self.stride.abs()).abs() > 1e-9 * self.stride.abs()
        {
            return None;
        }
        let (sin, cos) = turn_sin_cos(0.5 * angle);
        let v = Vec3::Y * sin;
        self.layout
            .shoes
            .push(Frame::new(center, Quat::new(cos, v.x, v.y, v.z)));
        self.layout.pins.push(end);
        self.pin = end;
        Some(())
    }
}

impl SinglePinSpec {
    /// The chain of the left or right track of `M113_Vehicle_SinglePin`,
    /// including its staggered road wheels, read from the model table
    /// ([crate::vehicle_models]) at the track offset in the chassis frame.
    pub fn m113(left: bool) -> Option<Self> {
        let parts = super::TrackedVehicleParts::model("M113_Vehicle_SinglePin")?;
        let side = usize::from(!left);
        parts.tracks[side].single_pin_spec(parts.origin(side)?)
    }

    /// Wrap up to 4096 shoes around a sprocket, idler and up to 4096
    /// common-radius road wheels. Inspect missing_distance before connecting
    /// the last shoe to the first.
    pub fn assemble(&self) -> Option<SinglePinLayout> {
        self.assemble_markers(false)
    }

    pub(super) fn assemble_markers(&self, full: bool) -> Option<SinglePinLayout> {
        let s = self.sprocket;
        let i = self.idler;
        let pitch = self.pitch;
        let rs = self.sprocket_radius;
        let ri = self.idler_radius + 0.9 * self.height;
        let rw = self.wheel_radius + 0.9 * self.height;
        let dx = s.x - i.x;
        if !(1..=4096).contains(&self.count)
            || self.road_wheels.len() > 4096
            || !s.is_finite()
            || !i.is_finite()
            || !dx.is_finite()
            || dx == 0.
            || ![
                rs,
                self.idler_radius,
                self.wheel_radius,
                pitch,
                self.height,
                2. * rs,
                2. * ri,
                rw,
                pitch * self.count as f64,
            ]
            .into_iter()
            .all(|x| x.is_normal() && x > 0.)
            || pitch > 2. * rs
            || pitch > 2. * ri
        {
            return None;
        }
        let ccw = dx > 0.;
        let sign = if ccw { -1. } else { 1. };
        let mut near_s = *self.road_wheels.first()?;
        let mut near_i = near_s;
        for &wheel in &self.road_wheels {
            if !wheel.is_finite() {
                return None;
            }
            if sign * wheel.x < sign * near_s.x {
                near_s = wheel;
            }
            if sign * wheel.x > sign * near_i.x {
                near_i = wheel;
            }
        }
        let start = s - Vec3::Z * rs;
        let mut chain = Chain {
            layout: SinglePinLayout {
                ccw,
                shoes: Vec::with_capacity(self.count),
                pins: vec![start],
                missing_distance: 0.,
            },
            pin: start,
            stride: -sign * pitch,
            remaining: self.count,
        };

        // Sprocket chord, top run, then idler chord. Chrono carries the
        // top run's orientation into the first idler shoe.
        let ds = sign * cardan_asin(pitch / (2. * rs));
        let mut angle = ds;
        while angle.abs() < PI && chain.remaining > 0 {
            chain.add(angle)?;
            angle += 2. * ds;
        }
        let dz = (s.z + rs) - (i.z + ri);
        angle = sign * (PI + camber_atan2(dz, dx.abs()));
        while sign * (i.x - chain.pin.x) > pitch && chain.remaining > 0 {
            chain.add(angle)?;
        }
        let di = sign * cardan_asin(pitch / (2. * ri));
        while angle.abs() < TAU && chain.remaining > 0 {
            chain.add(angle)?;
            angle += 2. * di;
        }

        // Descend to the road wheels. Retain the full turns in Chrono's
        // pitch angles so even the signs of the quaternions match.
        let dz = (i.z - ri) - (near_i.z - rw);
        angle = -TAU - sign * camber_atan2(dz, sign * (i.x - near_i.x));
        while sign * (chain.pin.x - near_i.x) > 0. && chain.remaining > 0 {
            chain.add(angle)?;
        }
        angle = if ccw { 0. } else { TAU };
        while sign * (chain.pin.x - near_s.x) > 0. && chain.remaining > 0 {
            chain.add(angle)?;
        }
        if chain.remaining % 2 == 1 {
            chain.add(angle)?;
        }

        // The two closing runs form the equal sides of an isosceles triangle.
        let delta = start - chain.pin;
        // ChTrackAssemblySinglePin computes the closing angle with
        // ChVector3::Length. One ulp in the gap can move every closing shoe.
        let direct = delta.norm_squared().sqrt();
        let gap = if full && direct.is_normal() {
            direct
        } else {
            delta.norm()
        };
        let length = pitch * chain.remaining as f64;
        if !gap.is_finite() {
            return None;
        }
        if length < gap {
            chain.layout.missing_distance = gap - length;
            while chain.remaining > 0 {
                chain.add(angle)?;
            }
        } else if chain.remaining > 0 {
            let alpha = sign * camber_atan2(delta.z, -sign * delta.x);
            // acos(gap / length), retaining the small difference near closure.
            let ratio = gap / length;
            let beta = 2. * cardan_asin(((1. - ratio) * 0.5).sqrt());
            let half = chain.remaining / 2;
            for a in [alpha - sign * beta, alpha + sign * beta] {
                for _ in 0..half {
                    chain.add(a)?;
                }
            }
        }
        Some(chain.layout)
    }
}

/// One ChSprocketSinglePin profile sector in its local XY drawing plane.
/// Connect points 0–1 and 2–3 by lines, and 1–2 by a counterclockwise arc.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SprocketTooth {
    pub points: [[f64; 2]; 4],
    pub center: [f64; 2],
    pub radius: f64,
    pub angles: [f64; 2],
}

/// The M113 ten-tooth sprocket drawing, starting at the bottom pocket.
pub fn m113_sprocket_profile() -> [SprocketTooth; TEETH] {
    let tooth = sprocket_tooth(TEETH, OUTER, CENTERS, ARC);
    std::array::from_fn(tooth)
}

/// The sectors of `ChSprocketSinglePin::GetProfile` by index, for a gear with `teeth` arcs of `radius` centred on the
/// circle `centers` and the addendum circle `outer`, in m.
pub(super) fn sprocket_tooth(
    teeth: usize,
    outer: f64,
    centers: f64,
    radius: f64,
) -> impl Fn(usize) -> SprocketTooth {
    let beta = TAU / teeth as f64;
    let y = (outer * outer + centers * centers - radius * radius) / (2. * centers);
    let x = (outer * outer - y * y).sqrt();
    let gamma = (x / radius).asin();
    let (a, b) = (outer * (beta / 2.).sin(), outer * (beta / 2.).cos());
    move |j| {
        let angle = PI - j as f64 * beta;
        let (s, c) = angle.sin_cos();
        let rotate = |[u, v]: [f64; 2]| [c * u - s * v, s * u + c * v];
        SprocketTooth {
            points: [[-a, b], [-x, y], [x, y], [a, b]].map(rotate),
            center: rotate([0., centers]),
            radius,
            angles: [angle + 1.5 * PI - gamma, angle + 1.5 * PI + gamma],
        }
    }
}

/// A geometric candidate before NSC or SMC filtering. The sprocket is A,
/// the shoe is B. The guide pin uses its own frictionless material in Chrono.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SprocketHit {
    pub guide: bool,
    pub contact: Contact,
}

/// What `SprocketSinglePinContactCB` reads of a sprocket and its shoes: the contacts of the two cylinders of a single-pin
/// shoe with the tooth arcs of the two gear planes, and of its guide pin with the sides of the sprocket. Lengths in m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SinglePinContacts {
    teeth: usize,
    outer: f64,
    centers: f64,
    arc: f64,
    separation: f64,
    backlash: f64,
    cylinder: f64,
    offsets: [f64; 2],
    guide_pin: Vec3,
}

impl SinglePinContacts {
    /// `ChSprocketSinglePin::GetCollisionCallback`: None for a sprocket or a shoe that is not valid, or a sprocket without
    /// the profile of a single-pin track.
    pub fn new(sprocket: &TrackSprocket, shoe: &SinglePinShoe) -> Option<Self> {
        let SprocketProfile::SinglePin {
            addendum_radius,
            arc_radius,
            arc_centers_radius,
            ..
        } = sprocket.profile
        else {
            return None;
        };
        (sprocket.valid() && shoe.valid()).then_some(Self {
            teeth: sprocket.teeth,
            outer: addendum_radius,
            centers: arc_centers_radius,
            arc: arc_radius,
            separation: sprocket.separation,
            backlash: sprocket.backlash,
            cylinder: shoe.cylinder_radius,
            offsets: [shoe.front_offset, shoe.rear_offset],
            guide_pin: shoe.guide_pin,
        })
    }

    /// The M113 sprocket and shoe.
    fn m113() -> Self {
        Self {
            teeth: TEETH,
            outer: OUTER,
            centers: CENTERS,
            arc: ARC,
            separation: 0.225,
            backlash: 0.02,
            cylinder: CYLINDER,
            offsets: [0.0535, -0.061],
            guide_pin: Vec3::new(0.045, 0., 0.0375),
        }
    }

    // Project a roller section onto the nearest concave pocket. The drawing's
    // bottom arc is centered on -Z. The envelope changes the acceptance test
    // only, leaving both physical witnesses and the signed distance unchanged.
    fn circle_profile(&self, origin: Vec3, rotation: Matrix33, loc: Vec3) -> Option<SprocketHit> {
        let (centers, arc, outer) = (self.centers, self.arc, self.outer);
        if loc.x * loc.x + loc.z * loc.z > centers * centers {
            return None;
        }
        let step = TAU / self.teeth as f64;
        let alpha = step * (loc.x.atan2(-loc.z) / step).round();
        let (sin, cos) = turn_sin_cos(alpha);
        let center = Vec3::new(centers * sin, loc.y, -centers * cos);
        let delta = center - loc;
        let distance2 = delta.norm_squared();
        let cutoff = (arc - ENVELOPE) - (self.cylinder + ENVELOPE);
        if distance2 <= cutoff * cutoff {
            return None;
        }
        let distance = distance2.sqrt();
        // ChVector3::operator/ multiplies by a single reciprocal.
        let normal = delta * distance.recip();
        let tooth = center - normal * arc;
        if tooth.x * tooth.x + tooth.z * tooth.z > outer * outer {
            return None;
        }
        Some(SprocketHit {
            guide: false,
            contact: Contact {
                normal: rotation * normal,
                point_a: origin + rotation * tooth,
                point_b: origin + rotation * (loc - normal * self.cylinder),
                depth: arc - self.cylinder - distance,
                effective_radius: 0.1,
            },
        })
    }

    /// Query one shoe against both gear planes in world coordinates.
    /// Returns up to five candidates in ChSprocketSinglePin callback order
    /// (front roller then rear, +Y before -Y, then optional lateral guide).
    /// Positive gaps inside the 5 mm envelope on each surface are preserved.
    /// Returns None for invalid poses or nearby roller axes parallel to gear planes.
    pub fn query(&self, gear: Frame, shoe: Frame, lateral: bool) -> Option<Vec<SprocketHit>> {
        for pose in [gear, shoe] {
            if !pose.position.is_finite()
                || !pose.rotation.is_finite()
                || (pose.rotation.norm() - 1.).abs() > 1e-10
            {
                return None;
            }
        }
        let mut hits = Vec::with_capacity(5);
        // ChSprocketSinglePin transforms the two cylinder centers and the shoe Y
        // axis with the body's stored matrix. Preserve the measured quaternions:
        // rounding the near-tangent witnesses changes the next contact forces.
        let gear_rotation = Matrix33::from_raw_quaternion(gear.rotation)?;
        let shoe_rotation = Matrix33::from_raw_quaternion(shoe.rotation)?;
        let to_gear = gear_rotation.transpose();
        let axis = to_gear * shoe_rotation.columns()[1];
        let reach = self.outer + self.cylinder + 2. * ENVELOPE;
        for offset in self.offsets {
            let world = shoe.position + shoe_rotation * (Vec3::X * offset);
            if (world - gear.position).norm_squared() > reach * reach {
                continue;
            }
            if axis.y.abs() <= 1e-14 {
                return None;
            }
            let center = to_gear * (world - gear.position);
            for plane in [0.5 * self.separation, -0.5 * self.separation] {
                let loc = center + axis * ((plane - center.y) / axis.y);
                if let Some(hit) = self.circle_profile(gear.position, gear_rotation, loc) {
                    hits.push(hit);
                }
            }
        }
        if lateral {
            let pin = shoe.position + shoe_rotation * self.guide_pin;
            let loc = to_gear * (pin - gear.position);
            if !loc.is_finite() {
                return None;
            }
            if loc.y.abs() >= self.backlash
                && loc.x * loc.x + loc.z * loc.z <= self.outer * self.outer
            {
                let normal = gear_rotation.columns()[1] * (-loc.y.signum());
                let depth = self.backlash - loc.y.abs();
                hits.push(SprocketHit {
                    guide: true,
                    contact: Contact {
                        normal,
                        point_a: pin - normal * depth,
                        point_b: pin,
                        depth,
                        effective_radius: 0.1,
                    },
                });
            }
        }
        // Extremely large common translations can erase the offsets entirely
        // when transforming back to world space. Reject inconsistent witnesses.
        for hit in &hits {
            let c = hit.contact;
            let error = (c.point_b - c.point_a) - c.normal * c.depth;
            if !error.is_finite() || error.norm() > 1e-8 * c.depth.abs().max(1.) {
                return None;
            }
        }
        Some(hits)
    }
}

/// [SinglePinContacts::query] for the M113 sprocket and shoe.
pub fn m113_sprocket_contacts(gear: Frame, shoe: Frame, lateral: bool) -> Option<Vec<SprocketHit>> {
    SinglePinContacts::m113().query(gear, shoe, lateral)
}
