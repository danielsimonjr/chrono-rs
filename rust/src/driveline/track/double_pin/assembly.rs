//! Initial chain geometry following ChTrackAssemblyDoublePin::Assemble and
//! the body placement of ChTrackShoeDoublePin::Initialize, with the joint
//! locations and types of ChTrackShoeDoublePin::Connect. All coordinates are
//! chassis-local in metres. The track lies in the sprocket XZ plane. This step
//! does not solve for tension or move the idler.
//!
//! Chrono lays out a clockwise track (idler ahead of the sprocket) with the
//! same code, whose source says it needs fixes. The layout of that case
//! follows the compiled code and may not close the loop.
//!
//! Chrono's sprocket wrap loop creates `teeth / 2` shoes after the first one
//! without testing the shoe count, and writes past the end of the shoe list
//! when fewer shoes exist. [DoublePinSpec::assemble] returns `None` for that
//! count.
use super::{DoublePinShoe, DoublePinSprocket, DoublePinTopology};
use crate::math::{Frame, Quat, Vec3};
use core::f64::consts::{PI, TAU};

type Point = [f64; 2];

/// Parameters of one double-pin track assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct DoublePinSpec {
    pub sprocket: Vec3,
    pub idler: Vec3,
    pub road_wheels: Vec<Vec3>,
    /// Teeth and assembly radius come from the gear.
    pub gear: DoublePinSprocket,
    /// Topology, connector length and shoe width come from the shoe.
    pub shoe: DoublePinShoe,
    /// Distance between the pins of the shoe body (GetShoeLength) in m.
    pub shoe_length: f64,
    /// Height of the shoe (GetHeight) in m.
    pub shoe_height: f64,
    pub idler_radius: f64,
    pub wheel_radius: f64,
    pub count: usize,
}

/// Body frames of one shoe. A one-connector shoe has no right connector, and
/// `connector_right` repeats the left frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DoublePinFrames {
    pub shoe: Frame,
    pub connector_left: Frame,
    pub connector_right: Frame,
}

/// Result of assembling a chain.
#[derive(Clone, Debug, PartialEq)]
pub struct DoublePinLayout {
    /// True when the sprocket is in front of the idler.
    pub ccw: bool,
    /// Shoes in assembly order.
    pub shoes: Vec<DoublePinFrames>,
    /// Extra length that the closing run needed. If positive, Chrono laid the
    /// remaining shoes horizontally and the chain is open.
    pub missing_distance: f64,
    /// Rear pin of the first shoe, which the last connector must reach.
    pub first_pin: Vec3,
    /// Front pin of the last connector.
    pub last_pin: Vec3,
}

impl DoublePinLayout {
    /// Separation of the last connector pin from the rear pin of the first shoe.
    pub fn closure_error(&self) -> f64 {
        (self.first_pin - self.last_pin).norm()
    }
}

/// The kind of joint that connects two bodies of a double-pin shoe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DoublePinJoint {
    Revolute,
    Spherical,
    Universal,
}

/// World locations of the four pins of one shoe in ChTrackShoeDoublePin::Connect.
/// A one-connector shoe has equal left and right locations.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DoublePinPins {
    /// Pins between the shoe body and its connectors.
    pub shoe_left: Vec3,
    pub shoe_right: Vec3,
    /// Pins between the connectors and the next shoe body.
    pub next_left: Vec3,
    pub next_right: Vec3,
}

impl DoublePinShoe {
    /// Pin locations of a shoe with the given body frames. `ccw` is the
    /// direction of assembly. `shoe_length` is the distance between the pins of
    /// the shoe body.
    pub fn pins(&self, shoe_length: f64, frames: &DoublePinFrames, ccw: bool) -> DoublePinPins {
        let sign = if ccw { 1. } else { -1. };
        let half = self.width / 2.;
        let (sl, cl) = (shoe_length / 2., self.connector_length / 2.);
        match self.topology {
            DoublePinTopology::TwoConnectors => DoublePinPins {
                shoe_left: frames.shoe.transform_point(Vec3::new(sign * sl, half, 0.)),
                shoe_right: frames.shoe.transform_point(Vec3::new(sign * sl, -half, 0.)),
                next_left: frames
                    .connector_left
                    .transform_point(Vec3::new(sign * cl, 0., 0.)),
                next_right: frames
                    .connector_right
                    .transform_point(Vec3::new(sign * cl, 0., 0.)),
            },
            DoublePinTopology::OneConnector => {
                let pin = frames.shoe.transform_point(Vec3::new(sign * sl, 0., 0.));
                let next = frames
                    .connector_left
                    .transform_point(Vec3::new(sign * cl, 0., 0.));
                DoublePinPins {
                    shoe_left: pin,
                    shoe_right: pin,
                    next_left: next,
                    next_right: next,
                }
            }
        }
    }

    /// Kinds of the two joint groups of Connect (shoe to connector, and
    /// connector to next shoe). Kinematic joints exist only for a one-connector
    /// shoe: without bushing data, the first shoe (index 0) uses a spherical joint
    /// and a universal joint, and every other shoe uses revolutes. A two-connector
    /// shoe always uses bushings, so `None` flags the missing bushing data that
    /// Chrono asserts on.
    pub fn joints(&self, bushings: bool, index: usize) -> Option<[DoublePinJoint; 2]> {
        match self.topology {
            DoublePinTopology::TwoConnectors => bushings.then_some([DoublePinJoint::Revolute; 2]),
            DoublePinTopology::OneConnector if bushings || index != 0 => {
                Some([DoublePinJoint::Revolute; 2])
            }
            DoublePinTopology::OneConnector => {
                Some([DoublePinJoint::Spherical, DoublePinJoint::Universal])
            }
        }
    }
}

struct Chain<'a> {
    spec: &'a DoublePinSpec,
    sign: f64,
    offset: f64,
    shoes: Vec<DoublePinFrames>,
    /// Front pin of the last connector, in the XZ plane.
    p2: Point,
}

fn rot(v: Point, angle: f64) -> Point {
    let (s, c) = angle.sin_cos();
    [v[0] * c - v[1] * s, v[0] * s + v[1] * c]
}

fn add(a: Point, b: Point) -> Point {
    [a[0] + b[0], a[1] + b[1]]
}

fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}

fn scale(a: Point, k: f64) -> Point {
    [a[0] * k, a[1] * k]
}

impl Chain<'_> {
    // ChTrackAssemblyDoublePin::CreateTrackShoe followed by ChTrackShoeDoublePin::Initialize.
    fn create(&mut self, ps: Point, pc: Point, shoe_angle: f64, connector_angle: f64) {
        let half = self.spec.shoe.width / 2.;
        let shoe = Vec3::new(ps[0], self.offset, ps[1]);
        let left = Vec3::new(pc[0], self.offset + half, pc[1]);
        let right = Vec3::new(pc[0], self.offset - half, pc[1]);
        let connector_rotation = Quat::from_axis_angle(Vec3::Y, -connector_angle);
        let (connector_left, connector_right) = match self.spec.shoe.topology {
            DoublePinTopology::TwoConnectors => (left, right),
            DoublePinTopology::OneConnector => {
                let middle = (left + right) * 0.5;
                (middle, middle)
            }
        };
        let connector_left = Frame::new(connector_left, connector_rotation);
        let connector_right = if self.spec.shoe.topology == DoublePinTopology::OneConnector {
            connector_left
        } else {
            Frame::new(connector_right, connector_rotation)
        };
        self.shoes.push(DoublePinFrames {
            shoe: Frame::new(shoe, Quat::from_axis_angle(Vec3::Y, -shoe_angle)),
            connector_left,
            connector_right,
        });
    }

    // One shoe whose pins follow the angle of the shoe body and the connector.
    fn add(&mut self, shoe_angle: f64, connector_angle: f64) {
        let (sl, cl) = (self.spec.shoe_length, self.spec.shoe.connector_length);
        let half_shoe = scale(rot([sl / 2., 0.], shoe_angle), self.sign);
        let ps = add(self.p2, half_shoe);
        let pc = add(
            add(ps, half_shoe),
            scale(rot([cl / 2., 0.], connector_angle), self.sign),
        );
        self.create(ps, pc, shoe_angle, connector_angle);
        self.p2 = add(pc, scale(rot([cl / 2., 0.], connector_angle), self.sign));
    }

    // A shoe with equal shoe and connector angles.
    fn add_straight(&mut self, angle: f64) {
        let (sl, cl) = (self.spec.shoe_length, self.spec.shoe.connector_length);
        let ps = add(self.p2, scale(rot([sl / 2., 0.], angle), self.sign));
        let pc = add(ps, scale(rot([(sl + cl) / 2., 0.], angle), self.sign));
        self.create(ps, pc, angle, angle);
        self.p2 = add(pc, scale(rot([cl / 2., 0.], angle), self.sign));
    }
}

impl DoublePinSpec {
    /// The M113 left or right double-pin track with one connector, from
    /// M113_Vehicle_DoublePin: 63 or 64 shoes, hard-coded in the C++ files as
    /// the JSON track assembly.
    pub fn m113(left: bool) -> Self {
        let y = if left { 1.0795 } else { -1.0795 };
        let xs = if left {
            [-0.655, -1.322, -1.989, -2.656, -3.322]
        } else {
            [-0.740, -1.407, -2.074, -2.740, -3.407]
        };
        Self {
            sprocket: Vec3::new(0., y, 0.),
            idler: Vec3::new(-3.83, y, -0.12),
            road_wheels: xs.map(|x| Vec3::new(x, y, -0.215)).to_vec(),
            gear: DoublePinSprocket::M113,
            shoe: DoublePinShoe::M113,
            shoe_length: 0.0984,
            shoe_height: 0.06,
            idler_radius: 0.255,
            wheel_radius: 0.305,
            count: if left { 63 } else { 64 },
        }
    }

    /// Wrap up to 4096 shoes around a sprocket, an idler and up to 4096
    /// common-radius road wheels. Inspect `missing_distance` before connecting
    /// the last shoe to the first. Returns `None` for invalid parameters and for
    /// fewer shoes than the first shoe plus half the teeth.
    pub fn assemble(&self) -> Option<DoublePinLayout> {
        let (s, i) = (self.sprocket, self.idler);
        let pitch = self.shoe_length + self.shoe.connector_length;
        let rs = self.gear.assembly_radius;
        let ri = self.idler_radius + 0.9 * self.shoe_height;
        let rw = self.wheel_radius + 1.1 * self.shoe_height;
        let n = self.count;
        if !self.gear.valid()
            || !self.shoe.valid()
            || !(1..=4096).contains(&n)
            || n < 1 + self.gear.teeth / 2
            || self.road_wheels.is_empty()
            || self.road_wheels.len() > 4096
            || !s.is_finite()
            || !i.is_finite()
            || s.x == i.x
            || ![
                self.shoe_length,
                self.shoe_height,
                self.idler_radius,
                self.wheel_radius,
                ri,
                rw,
            ]
            .into_iter()
            .all(|v| v.is_normal() && v > 0.)
            || !(pitch / (2. * ri)).is_finite()
            || pitch > 2. * ri
        {
            return None;
        }
        let (mut front, mut rear) = (self.road_wheels[0], self.road_wheels[0]);
        for &wheel in &self.road_wheels {
            if !wheel.is_finite() {
                return None;
            }
            if wheel.x > front.x {
                front = wheel;
            }
            if wheel.x < rear.x {
                rear = wheel;
            }
        }
        let ccw = s.x > i.x;
        let sign = if ccw { 1. } else { -1. };
        let (wheel_sprocket, wheel_idler) = if ccw { (front, rear) } else { (rear, front) };
        let (sp, ip) = ([s.x, s.z], [i.x, i.z]);
        let (wsp, wip) = (
            [wheel_sprocket.x, wheel_sprocket.z],
            [wheel_idler.x, wheel_idler.z],
        );
        let (sl, cl) = (self.shoe_length, self.shoe.connector_length);
        let mut chain = Chain {
            spec: self,
            sign,
            offset: s.y,
            shoes: Vec::with_capacity(n),
            p2: [0., 0.],
        };

        // 1. Shoes around the sprocket. The first connector is horizontal under
        // the sprocket and its shoe tilts towards the nearest road wheel.
        let sprocket_bottom = [sp[0], sp[1] - rs];
        let wheel_bottom = [wsp[0], wsp[1] - rw];
        let pc = sprocket_bottom;
        chain.p2 = add(pc, scale([cl / 2., 0.], sign));
        let a = sub(pc, scale([cl / 2., 0.], sign));
        let angle = sign * (a[1] - wheel_bottom[1]).atan2(sign * (a[0] - wheel_bottom[0]));
        let ps = sub(a, scale(rot([sl / 2., 0.], angle), sign));
        chain.create(ps, pc, angle, 0.);
        let p0 = sub(ps, scale(rot([sl / 2., 0.], angle), sign));
        let delta = sign * TAU / self.gear.teeth as f64;
        for k in 1..=self.gear.teeth / 2 {
            let k = k as f64 * delta;
            let a = [sp[0] + rs * k.sin(), sp[1] - rs * k.cos()];
            let angle = sign * (a[1] - chain.p2[1]).atan2(sign * (a[0] - chain.p2[0]));
            chain.add(angle - sign * 0.07, angle + sign * 0.2);
        }

        // 2. Shoes between the sprocket and the idler, parallel to the line
        // through the top of both.
        let dy = (sp[1] + rs) - (ip[1] + ri);
        let dx = sign * (sp[0] - ip[0]);
        let mut angle = if ccw {
            PI + dy.atan2(dx)
        } else {
            -PI - dy.atan2(dx)
        };
        while sign * (chain.p2[0] - ip[0]) > pitch && chain.shoes.len() < n {
            chain.add_straight(angle);
        }

        // 3. Shoes around the idler until they pass under it.
        let step = sign * (pitch / (2. * ri)).asin();
        while angle.abs() < TAU && chain.shoes.len() < n {
            chain.add_straight(angle);
            angle += 2. * step;
        }

        // 4. Shoes down to the road wheel nearest the idler.
        let dy = (wip[1] - rw) - (ip[1] - ri);
        let dx = sign * (wip[0] - ip[0]);
        let angle = if ccw { dy.atan2(dx) } else { -dy.atan2(dx) };
        while sign * (wip[0] - chain.p2[0]) > 0. && chain.shoes.len() < n {
            chain.add_straight(angle);
        }

        // 5. Horizontal shoes under the road wheels.
        while sign * (wsp[0] - chain.p2[0]) > 0. && chain.shoes.len() < n {
            chain.add_straight(0.);
        }

        // 6. An odd remainder gets one shoe tilted towards the first shoe.
        let toward_start = |p2: Point| sign * (p0[1] - p2[1]).atan2(sign * (p0[0] - p2[0]));
        if (n - chain.shoes.len()) % 2 == 1 {
            chain.add_straight(toward_start(chain.p2));
        }

        // 7. If the remaining shoes cannot span the gap, lay them horizontally.
        let left = n - chain.shoes.len();
        let d = sub(p0, chain.p2);
        let gap = (d[0] * d[0] + d[1] * d[1]).sqrt();
        let reach = pitch * left as f64;
        let mut missing_distance = 0.;
        if reach < gap {
            missing_distance = gap - reach;
            while chain.shoes.len() < n {
                chain.add_straight(0.);
            }
        } else if left > 0 {
            // 8. The remaining shoes form the two equal sides of an isosceles
            // triangle with the gap.
            let alpha = toward_start(chain.p2);
            let beta = (gap / reach).acos();
            for angle in [alpha - sign * beta, alpha + sign * beta] {
                for _ in 0..left / 2 {
                    chain.add_straight(angle);
                }
            }
        }
        let layout = DoublePinLayout {
            ccw,
            first_pin: Vec3::new(p0[0], s.y, p0[1]),
            last_pin: Vec3::new(chain.p2[0], s.y, chain.p2[1]),
            shoes: chain.shoes,
            missing_distance,
        };
        let finite = layout.shoes.iter().all(|f| {
            [f.shoe, f.connector_left, f.connector_right]
                .iter()
                .all(|f| f.position.is_finite() && f.rotation.is_finite())
        });
        (finite && layout.shoes.len() == n).then_some(layout)
    }
}
