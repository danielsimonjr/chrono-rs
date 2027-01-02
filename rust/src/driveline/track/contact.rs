//! `ChTrackContactManager`: the contacts of the chassis, the sprockets, the idlers
//! and one track shoe on each side of a tracked vehicle or a track test rig.
//!
//! The manager reads the contacts that a contact container reports, keeps those of
//! the monitored parts in one list per part, and can collect one table row per call
//! with the local contact points. It does not change any contact.
//!
//! The parts are bodies of a multibody system, named here by index. A contact names
//! its two bodies by index too, with its points, its contact plane, its signed
//! distance and its force and torque in the contact plane, as
//! `ChContactContainer::ReportContactCallback::OnReportContact` receives them.
//!
//! As in Chrono:
//! * A contact with a positive distance, or with a force of exactly zero, is ignored.
//! * The same force and torque are stored for a part as body A and as body B: the
//!   manager does not change their sign. They act on body B.
//! * A contact between a monitored shoe and the sprocket of its own side is not a
//!   shoe contact.
//! * The wheel and roller flags select nothing: [TrackContactManager::in_contact] is
//!   false for them.
//! * The parts are captured at the first call of a `process` method; a later change
//!   of the monitored shoe index has no effect.
//! * A rig clears the chassis flag and all flags of the other side before it reads
//!   the contacts, after the test for an empty set of flags.
//!
//! Differences from Chrono:
//! * A monitored shoe index past the end of the chain monitors no shoe. Chrono then
//!   reads a null shoe in `OnReportContact` when a shoe flag is set (by inspection of
//!   ChTrackContactManager.cpp: `Process` keeps both shoes null when either index is
//!   out of range, and the shoe branches dereference them). For a vehicle, Chrono
//!   captures both shoes or neither; the port captures each side on its own. The two
//!   differ only where Chrono reads a null shoe.
//! * [TrackContactManager::sprocket_resistive_torque] is `None` for a side without a
//!   sprocket. Chrono reads a null sprocket for the other side of a rig.
//! * [TrackContactManager::rows] holds the collected numbers; Chrono writes them as
//!   text with six significant digits.
//! * [TrackContactManager::sprocket_resistive_torque] is the torque on the sprocket,
//!   as current Chrono implements it (#945): the force and torque of a contact with
//!   the sprocket as body A change sign. Pre-#945 Chrono added them with the sign of
//!   body B, so its sum depended on the order of the two bodies in each contact;
//!   [TrackContactManager::compiled_quirks] keeps that historical sum.

use super::Rgb;
use crate::cxx_text::stream;
use crate::math::{Frame, Vec3};
use crate::physics::{Body, Error, System};

/// `TrackedCollisionFlag`: bit flags of the monitored parts.
pub mod flag {
    pub const NONE: u32 = 0;
    pub const CHASSIS: u32 = 1 << 0;
    pub const SPROCKET_LEFT: u32 = 1 << 1;
    pub const SPROCKET_RIGHT: u32 = 1 << 2;
    pub const IDLER_LEFT: u32 = 1 << 3;
    pub const IDLER_RIGHT: u32 = 1 << 4;
    pub const WHEELS_LEFT: u32 = 1 << 5;
    pub const WHEELS_RIGHT: u32 = 1 << 6;
    pub const SHOES_LEFT: u32 = 1 << 7;
    pub const SHOES_RIGHT: u32 = 1 << 8;
    pub const ROLLERS_LEFT: u32 = 1 << 9;
    pub const ROLLERS_RIGHT: u32 = 1 << 10;
    pub const ALL: u32 = 0xFFFF;
}

/// Flags of the parts of each side, left first.
const SIDE_FLAGS: [u32; 2] = [
    flag::SPROCKET_LEFT
        | flag::IDLER_LEFT
        | flag::WHEELS_LEFT
        | flag::SHOES_LEFT
        | flag::ROLLERS_LEFT,
    flag::SPROCKET_RIGHT
        | flag::IDLER_RIGHT
        | flag::WHEELS_RIGHT
        | flag::SHOES_RIGHT
        | flag::ROLLERS_RIGHT,
];

/// The bodies of a tracked vehicle or rig that the manager can monitor, by index.
/// Index 0 of each pair is the left side. A rig has the parts of one side only.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TrackParts {
    /// The chassis body.
    pub chassis: usize,
    /// The gear body of each sprocket.
    pub sprocket: [Option<usize>; 2],
    /// The wheel body of each idler.
    pub idler: [Option<usize>; 2],
    /// The shoe bodies of each chain, in chain order.
    pub shoes: [Vec<usize>; 2],
}

/// One contact as a contact container reports it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReportedContact {
    pub body_a: usize,
    pub body_b: usize,
    /// Contact point on body A in world coordinates, in m.
    pub point_a: Vec3,
    /// Contact point on body B in world coordinates, in m.
    pub point_b: Vec3,
    /// Axes of the contact plane in world coordinates: the normal and the two
    /// tangents, the columns of the C++ matrix.
    pub plane: [Vec3; 3],
    /// Signed distance in m, negative on penetration.
    pub distance: f64,
    /// Force in N in the contact plane axes.
    pub force: Vec3,
    /// Torque in N·m in the contact plane axes.
    pub torque: Vec3,
}

/// `ContactInfo`: a contact stored for a monitored part.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PartContact {
    /// The contact point on the part in world coordinates, in m.
    pub point: Vec3,
    /// True when the part is body A of the contact. The force and the torque act
    /// on body B.
    pub body_a: bool,
    /// Axes of the contact plane in world coordinates.
    pub plane: [Vec3; 3],
    /// Force in N in the contact plane axes.
    pub force: Vec3,
    /// Torque in N·m in the contact plane axes.
    pub torque: Vec3,
}

impl PartContact {
    /// Contact plane components in world axes, with the sign of the part: the container
    /// reports forces and torques on body B. `compiled_quirks` keeps the sign of body B.
    fn on_part(&self, v: Vec3, compiled_quirks: bool) -> Vec3 {
        let sign = if self.body_a && !compiled_quirks {
            -1.
        } else {
            1.
        };
        (self.plane[0] * v.x + self.plane[1] * v.y + self.plane[2] * v.z) * sign
    }

    fn new(point: Vec3, body_a: bool, c: &ReportedContact) -> Self {
        Self {
            point,
            body_a,
            plane: c.plane,
            force: c.force,
            torque: c.torque,
        }
    }
}

/// The monitored parts, in the order of the lists and of the counts of a row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MonitoredPart {
    Chassis = 0,
    SprocketLeft = 1,
    SprocketRight = 2,
    IdlerLeft = 3,
    IdlerRight = 4,
    ShoeLeft = 5,
    ShoeRight = 6,
}

/// The parts captured at the first call of a `process` method.
#[derive(Clone, Debug, Default, PartialEq)]
struct Captured {
    chassis: usize,
    sprocket: [Option<usize>; 2],
    idler: [Option<usize>; 2],
    shoe: [Option<usize>; 2],
}

/// A segment that shows a contact normal or force, in the world frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactSegment {
    /// The contact point and the end of the normal or force, in m.
    pub ends: [Vec3; 2],
    pub color: Rgb,
}

/// `ChTrackContactManager`.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackContactManager {
    /// Add the stored forces and torques of the sprocket with the sign of body B in
    /// [Self::sprocket_resistive_torque], as pre-#945 C++ code did. False by default.
    pub compiled_quirks: bool,
    flags: u32,
    collect: bool,
    shoe_index: [usize; 2],
    render_normals: bool,
    render_forces: bool,
    scale_forces: f64,
    parts: Option<Captured>,
    lists: [Vec<PartContact>; 7],
    rows: Vec<Vec<f64>>,
}

impl Default for TrackContactManager {
    fn default() -> Self {
        Self::new()
    }
}

impl TrackContactManager {
    /// No flags, no collection, shoe 0 on each side, no rendering and a force scale
    /// of 1e-3, as in Chrono.
    pub fn new() -> Self {
        Self {
            compiled_quirks: false,
            flags: 0,
            collect: false,
            shoe_index: [0, 0],
            render_normals: false,
            render_forces: false,
            scale_forces: 1e-3,
            parts: None,
            lists: Default::default(),
            rows: Vec::new(),
        }
    }

    /// `MonitorContacts`: add the given [flag] bits to the monitored parts.
    pub fn monitor_contacts(&mut self, flags: u32) {
        self.flags |= flags;
    }

    pub fn flags(&self) -> u32 {
        self.flags
    }

    /// `SetContactCollection`: collect one row per `process` call with contacts.
    pub fn set_contact_collection(&mut self, collect: bool) {
        self.collect = collect;
    }

    /// `SetTrackShoeIndexLeft` (side 0) and `SetTrackShoeIndexRight` (side 1).
    /// Side indices other than 0 and 1 are rejected.
    pub fn set_track_shoe_index(&mut self, side: usize, index: usize) -> Option<()> {
        *self.shoe_index.get_mut(side)? = index;
        Some(())
    }

    /// `SetRenderNormals`: [Self::render_segments] draws the contact normals.
    pub fn set_render_normals(&mut self, render: bool) {
        self.render_normals = render;
    }

    /// `SetRenderForces`: [Self::render_segments] draws the forces scaled by `scale` in
    /// m/N. A non-finite scale is rejected.
    pub fn set_render_forces(&mut self, render: bool, scale: f64) -> Option<()> {
        scale.is_finite().then(|| {
            self.render_forces = render;
            self.scale_forces = scale;
        })
    }

    /// The rendering settings: normals, forces and force scale.
    pub fn render_settings(&self) -> (bool, bool, f64) {
        (self.render_normals, self.render_forces, self.scale_forces)
    }

    /// `Process(ChTrackedVehicle*)`: read the contacts of a vehicle at `time` in s.
    /// `frames` holds the pose of each body by index, for the local points of a row.
    /// `None`, with the state unchanged, when a part or a contact names a body
    /// without a frame or two monitored parts name the same body (in Chrono they
    /// are distinct bodies).
    pub fn process_vehicle(
        &mut self,
        time: f64,
        parts: &TrackParts,
        frames: &[Frame],
        contacts: &[ReportedContact],
    ) -> Option<()> {
        let captured = self.capture(parts, [true, true]);
        self.validate(time, &captured, frames, contacts)?;
        self.parts = Some(captured.clone());
        if self.flags != 0 {
            self.read(time, &captured, frames, contacts);
        }
        Some(())
    }

    /// `Process(ChTrackTestRig*)`: read the contacts of a rig with the track of
    /// `side` (0 left, 1 right). The parts of the other side are ignored.
    pub fn process_rig(
        &mut self,
        side: usize,
        time: f64,
        parts: &TrackParts,
        frames: &[Frame],
        contacts: &[ReportedContact],
    ) -> Option<()> {
        if side > 1 {
            return None;
        }
        let captured = self.capture(parts, [side == 0, side == 1]);
        self.validate(time, &captured, frames, contacts)?;
        self.parts = Some(captured.clone());
        if self.flags != 0 {
            self.flags &= !flag::CHASSIS & !SIDE_FLAGS[1 - side];
            self.read(time, &captured, frames, contacts);
        }
        Some(())
    }

    /// The parts of the first call, or those of `parts` for the given sides.
    fn capture(&self, parts: &TrackParts, sides: [bool; 2]) -> Captured {
        if let Some(captured) = &self.parts {
            return captured.clone();
        }
        let mut captured = Captured {
            chassis: parts.chassis,
            ..Captured::default()
        };
        for side in 0..2 {
            if sides[side] {
                captured.sprocket[side] = parts.sprocket[side];
                captured.idler[side] = parts.idler[side];
                captured.shoe[side] = parts.shoes[side].get(self.shoe_index[side]).copied();
            }
        }
        captured
    }

    /// Every body that the call reads must have a frame.
    fn validate(
        &self,
        time: f64,
        captured: &Captured,
        frames: &[Frame],
        contacts: &[ReportedContact],
    ) -> Option<()> {
        let named = [captured.chassis]
            .into_iter()
            .chain(captured.sprocket.iter().flatten().copied())
            .chain(captured.idler.iter().flatten().copied())
            .chain(captured.shoe.iter().flatten().copied())
            .chain(contacts.iter().flat_map(|c| [c.body_a, c.body_b]));
        let mut parts: Vec<usize> = [captured.chassis]
            .into_iter()
            .chain(captured.sprocket.iter().flatten().copied())
            .chain(captured.idler.iter().flatten().copied())
            .chain(captured.shoe.iter().flatten().copied())
            .collect();
        let count = parts.len();
        parts.sort_unstable();
        parts.dedup();
        let ok = time.is_finite()
            && parts.len() == count
            && named.into_iter().all(|id| id < frames.len())
            && contacts.iter().all(|c| {
                [c.point_a, c.point_b, c.force, c.torque]
                    .iter()
                    .chain(&c.plane)
                    .all(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite())
                    && !c.distance.is_nan()
            });
        ok.then_some(())
    }

    /// The lists and the row of one call, with valid inputs and some flag set.
    fn read(
        &mut self,
        time: f64,
        captured: &Captured,
        frames: &[Frame],
        contacts: &[ReportedContact],
    ) {
        for list in &mut self.lists {
            list.clear();
        }
        for c in contacts {
            self.report(captured, c);
        }
        if self.collect && self.lists.iter().any(|l| !l.is_empty()) {
            let mut row = vec![time];
            row.extend(self.lists.iter().map(|l| l.len() as f64));
            let owners = [
                Some(captured.chassis),
                captured.sprocket[0],
                captured.sprocket[1],
                captured.idler[0],
                captured.idler[1],
                captured.shoe[0],
                captured.shoe[1],
            ];
            for (list, owner) in self.lists.iter().zip(owners) {
                // A list is only filled for a part that exists.
                let Some(owner) = owner else { continue };
                for c in list {
                    let local = frames[owner].inverse_transform_point(c.point);
                    row.extend([local.x, local.y, local.z]);
                }
            }
            self.rows.push(row);
        }
    }

    /// `OnReportContact`.
    fn report(&mut self, captured: &Captured, c: &ReportedContact) {
        if c.distance > 0. || (c.force.x == 0. && c.force.y == 0. && c.force.z == 0.) {
            return;
        }
        let set = |f: u32| self.flags & f != 0;
        // The points of a contact on `body`: once as body A and once as body B.
        let on = |body: Option<usize>, enabled: bool, skip: Option<usize>| {
            let body = body.filter(|_| enabled);
            let a = (body == Some(c.body_a) && skip != Some(c.body_b)).then_some((c.point_a, true));
            let b =
                (body == Some(c.body_b) && skip != Some(c.body_a)).then_some((c.point_b, false));
            a.into_iter().chain(b)
        };
        let found = [
            (
                MonitoredPart::Chassis,
                on(Some(captured.chassis), set(flag::CHASSIS), None),
            ),
            (
                MonitoredPart::SprocketLeft,
                on(captured.sprocket[0], set(flag::SPROCKET_LEFT), None),
            ),
            (
                MonitoredPart::SprocketRight,
                on(captured.sprocket[1], set(flag::SPROCKET_RIGHT), None),
            ),
            (
                MonitoredPart::ShoeLeft,
                on(
                    captured.shoe[0],
                    set(flag::SHOES_LEFT),
                    captured.sprocket[0],
                ),
            ),
            (
                MonitoredPart::ShoeRight,
                on(
                    captured.shoe[1],
                    set(flag::SHOES_RIGHT),
                    captured.sprocket[1],
                ),
            ),
            (
                MonitoredPart::IdlerLeft,
                on(captured.idler[0], set(flag::IDLER_LEFT), None),
            ),
            (
                MonitoredPart::IdlerRight,
                on(captured.idler[1], set(flag::IDLER_RIGHT), None),
            ),
        ];
        for (part, points) in found {
            for (point, body_a) in points {
                self.lists[part as usize].push(PartContact::new(point, body_a, c));
            }
        }
    }

    /// `InContact`: whether the part of a single [flag] bit had a contact at the
    /// last `process` call. False for the wheel and roller flags and for any other
    /// value.
    pub fn in_contact(&self, part: u32) -> bool {
        let index = match part {
            flag::CHASSIS => MonitoredPart::Chassis,
            flag::SPROCKET_LEFT => MonitoredPart::SprocketLeft,
            flag::SPROCKET_RIGHT => MonitoredPart::SprocketRight,
            flag::IDLER_LEFT => MonitoredPart::IdlerLeft,
            flag::IDLER_RIGHT => MonitoredPart::IdlerRight,
            flag::SHOES_LEFT => MonitoredPart::ShoeLeft,
            flag::SHOES_RIGHT => MonitoredPart::ShoeRight,
            _ => return false,
        };
        !self.lists[index as usize].is_empty()
    }

    /// The contacts of a part at the last `process` call.
    pub fn contacts(&self, part: MonitoredPart) -> &[PartContact] {
        &self.lists[part as usize]
    }

    /// `GetSprocketResistiveTorque`: the torque of the contacts on the sprocket of
    /// `side` (0 left, 1 right) about its gear center `center` (m), in world axes and
    /// N·m: the sum of the moments of the stored forces and of the stored torques.
    /// The contact container reports both on body B, so they change sign where the
    /// sprocket is body A, matching current C++ (#945); with [Self::compiled_quirks]
    /// they keep the historical pre-#945 sign of body B. `None` for a side without a
    /// sprocket or before the first `process` call.
    pub fn sprocket_resistive_torque(&self, side: usize, center: Vec3) -> Option<Vec3> {
        self.parts.as_ref()?.sprocket.get(side).copied().flatten()?;
        let list = &self.lists[1 + side];
        Some(list.iter().fold(Vec3::ZERO, |torque, c| {
            let force = c.on_part(c.force, self.compiled_quirks);
            torque + (c.point - center).cross(force) + c.on_part(c.torque, self.compiled_quirks)
        }))
    }

    /// The collected rows: time, the contact counts of the chassis, the left and
    /// right sprockets, the left and right idlers and the left and right monitored
    /// shoes, and then the contact points in the frame of each part, in that order.
    pub fn rows(&self) -> &[Vec<f64>] {
        &self.rows
    }

    /// The segments that a visual system draws after the last `process` call
    /// (`ChTrackedVehicleVisualSystemIrrlicht::renderOtherGraphics`): per contact its
    /// normal, 0.4 m long, and its force, as [Self::set_render_normals] and
    /// [Self::set_render_forces] ask. The lists come in the order sprockets, shoes,
    /// idlers and chassis, left before right. Contacts of a sprocket are drawn on its
    /// outer gear only: on the side of the gear centre away from the chassis, along the
    /// axle of the gear pose in `frames`. The force is that on the part, in world axes.
    /// With [Self::compiled_quirks] the drawing is that of the C++ code: the components of
    /// the force in the contact plane are taken as world components, the side of a sprocket
    /// is that along the world Y axis, whatever the heading, and the forces of the right
    /// sprocket are those of its inner gear (ChTrackedVehicleVisualSystemIrrlicht.cpp:149).
    /// `None` when a sprocket with contacts has no frame.
    pub fn render_segments(&self, frames: &[Frame]) -> Option<Vec<ContactSegment>> {
        const NORMAL_LENGTH: f64 = 0.4;
        const DARK: Rgb = [0.31, 0., 0.];
        const FORCE: Rgb = [0.71, 0., 0.];
        let mut out = Vec::new();
        for part in [
            MonitoredPart::SprocketLeft,
            MonitoredPart::SprocketRight,
            MonitoredPart::ShoeLeft,
            MonitoredPart::ShoeRight,
            MonitoredPart::IdlerLeft,
            MonitoredPart::IdlerRight,
            MonitoredPart::Chassis,
        ] {
            let side = match part {
                MonitoredPart::SprocketLeft => Some(0),
                MonitoredPart::SprocketRight => Some(1),
                _ => None,
            };
            for c in self.contacts(part) {
                let (mut normal, mut force) = (self.render_normals, self.render_forces);
                if let Some(side) = side {
                    let gear = *frames.get(self.parts.as_ref()?.sprocket[side]?)?;
                    let y = if self.compiled_quirks {
                        c.point.y - gear.position.y
                    } else {
                        gear.inverse_transform_point(c.point).y
                    };
                    let outer = if side == 0 { y > 0. } else { y < 0. };
                    normal &= outer;
                    force &= if self.compiled_quirks { y > 0. } else { outer };
                }
                let mut draw = |along: Vec3, color: Rgb| {
                    let ends = [c.point, c.point + along];
                    out.push(ContactSegment { ends, color });
                };
                if normal {
                    draw(c.plane[0] * NORMAL_LENGTH, DARK);
                }
                if force {
                    let color = if side.is_some() { DARK } else { FORCE };
                    let along = if self.compiled_quirks {
                        c.force
                    } else {
                        c.on_part(c.force, false)
                    };
                    draw(along * self.scale_forces, color);
                }
            }
        }
        Some(out)
    }

    /// `WriteContacts`: the text of the collected rows, each number with six digits and
    /// followed by a comma, or `None` when collection is off or no flag is set.
    pub fn write_contacts(&self) -> Option<String> {
        (self.collect && self.flags != 0).then(|| {
            self.rows
                .iter()
                .map(|row| row.iter().map(|&v| stream(v) + ",").collect::<String>() + "\n")
                .collect()
        })
    }
}

/// `VehiclePartTag`: the part tag that `VehicleObjTag::Generate` stores in the lower 16 bits
/// of a body tag, below the vehicle tag (ChSubsysDefs.cpp:27-37).
pub mod part_tag {
    pub const CHASSIS: u16 = 0xDD00;
    pub const CHASSIS_REAR: u16 = 0xDD01;
    pub const SUBCHASSIS: u16 = 0xEE00;
    pub const SUSPENSION: u16 = 0xEE01;
    pub const STEERING: u16 = 0xEE02;
    pub const ANTIROLLBAR: u16 = 0xEE03;
    pub const WHEEL: u16 = 0xEE04;
    pub const TIRE: u16 = 0xEE05;
    pub const SPROCKET: u16 = 0xFF00;
    pub const IDLER: u16 = 0xFF01;
    pub const TRACK_WHEEL: u16 = 0xFF02;
    pub const SHOE: u16 = 0xFF03;
    pub const TRACK_SUSPENSION: u16 = 0xFF04;
}

/// `ChCollisionInfo` as the narrow phase gives it: the two bodies by index, the
/// two points in world coordinates in m, the unit normal from A to B in world axes
/// and the signed distance in m, negative on penetration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Collision {
    pub body_a: usize,
    pub body_b: usize,
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub normal: Vec3,
    pub distance: f64,
}

impl Collision {
    /// `SwapModels`: exchange the bodies and the points and reverse the normal.
    #[must_use]
    pub fn swapped(self) -> Self {
        Self {
            body_a: self.body_b,
            body_b: self.body_a,
            point_a: self.point_b,
            point_b: self.point_a,
            normal: -self.normal,
            distance: self.distance,
        }
    }
}

/// `ChTrackCollisionManager`: a narrow-phase filter that keeps the collisions of
/// track shoes with idlers, road wheels and the ground for a custom contact force,
/// and stops the contact container from making a contact for them.
///
/// A collision with a shoe as body B is kept as it is; one with a shoe as body A is
/// kept with the bodies swapped, so a kept collision always has the shoe as body B.
/// A collision whose normal, in the frame of the other body, has a lateral (Y)
/// component above 0.8 in magnitude is taken as a guide pin contact and left to the
/// container. Any body that is not an idler or a road wheel counts as ground. When
/// both bodies are shoes, the test with the shoe as body B comes first.
///
/// `ChTrackedVehicle::EnableCustomContact` creates the manager only when the custom
/// contact overrides at least one of the three contacts: [Self::new] returns `None`
/// otherwise. Chrono also lets a pair through when either body is not a `ChBody`;
/// here every collision is between bodies.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackCollisionManager {
    idler_shoe: bool,
    wheel_shoe: bool,
    ground_shoe: bool,
    idler: Vec<Collision>,
    wheel: Vec<Collision>,
    ground: Vec<Collision>,
}

/// `nrm_threshold`: the lateral normal component of a guide pin contact.
const LATERAL_THRESHOLD: f64 = 0.8;

impl TrackCollisionManager {
    /// A manager that keeps the collisions of shoes with idlers, road wheels and the
    /// ground for the enabled kinds, or `None` when no kind is enabled.
    pub fn new(idler_shoe: bool, wheel_shoe: bool, ground_shoe: bool) -> Option<Self> {
        (idler_shoe || wheel_shoe || ground_shoe).then(|| Self {
            idler_shoe,
            wheel_shoe,
            ground_shoe,
            idler: Vec::new(),
            wheel: Vec::new(),
            ground: Vec::new(),
        })
    }

    /// The manager of a custom contact, as `EnableCustomContact` makes it.
    pub fn for_contact(contact: &dyn TrackCustomContact) -> Option<Self> {
        Self::new(
            contact.overrides_idler_contact(),
            contact.overrides_wheel_contact(),
            contact.overrides_ground_contact(),
        )
    }

    /// `Reset`: empty the three lists. A tracked vehicle calls it before each
    /// collision detection.
    pub fn reset(&mut self) {
        self.idler.clear();
        self.wheel.clear();
        self.ground.clear();
    }

    /// `OnNarrowphase`: return true to let the container make a contact for the
    /// collision. `tags` are the part tags of bodies A and B and `rotations` their
    /// world orientations.
    pub fn on_narrowphase(
        &mut self,
        collision: &Collision,
        tags: [u16; 2],
        rotations: [crate::math::Quat; 2],
    ) -> bool {
        for shoe in [1, 0] {
            if tags[shoe] != part_tag::SHOE {
                continue;
            }
            let other = 1 - shoe;
            let local = rotations[other].conjugate().rotate(collision.normal);
            if local.y.abs() > LATERAL_THRESHOLD {
                return true;
            }
            let kept = if shoe == 1 {
                *collision
            } else {
                collision.swapped()
            };
            let tag = tags[other];
            if self.idler_shoe && tag == part_tag::IDLER {
                self.idler.push(kept);
                return false;
            }
            if self.wheel_shoe && tag == part_tag::TRACK_WHEEL {
                self.wheel.push(kept);
                return false;
            }
            if self.ground_shoe && tag != part_tag::IDLER && tag != part_tag::TRACK_WHEEL {
                self.ground.push(kept);
                return false;
            }
        }
        true
    }

    /// The kept collisions with idlers, road wheels and the ground.
    pub fn collisions(&self) -> [&[Collision]; 3] {
        [&self.idler, &self.wheel, &self.ground]
    }
}

/// A force of a custom contact on one body: the body, the force in N in world axes
/// and its point of application in world coordinates in m (`ChLoadBodyForce` with
/// world force and point).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyForce {
    pub body: usize,
    pub force: Vec3,
    pub point: Vec3,
}

/// The state of a body of a kept collision that a custom contact law reads, as the
/// `ChBody` arguments of the C++ force methods give it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactBody {
    /// Mass in kg.
    pub mass: f64,
    /// Center of mass in world coordinates, in m.
    pub position: Vec3,
    /// Velocity of the center of mass in world axes, in m/s.
    pub velocity: Vec3,
    /// Angular velocity in world axes, in rad/s.
    pub angular_velocity: Vec3,
    /// A fixed body gets no load from a ground collision.
    pub fixed: bool,
}

impl ContactBody {
    /// The state of a body of a [System].
    pub fn of(body: &Body) -> Self {
        Self {
            mass: body.mass(),
            position: body.position,
            velocity: body.velocity,
            angular_velocity: body.angular_velocity,
            fixed: body.fixed,
        }
    }

    /// `GetContactPointSpeed`: the velocity in m/s of the body point at `point` in
    /// world coordinates.
    pub fn point_velocity(&self, point: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(point - self.position)
    }
}

/// `ChTrackCustomContact`: the contact forces between track shoes and idlers, road
/// wheels or the ground in place of those of the contact container.
///
/// A kind is replaced when its `overrides_*` method returns true; its force method
/// then gives the force on the shoe, body B of the collision, at the shoe point, in
/// world axes. `bodies` holds the states of bodies A and B of the collision. A force
/// method that is not provided returns `None`, where Chrono throws.
pub trait TrackCustomContact {
    /// `SupportsCheckpoint`: true for a contact that carries no state between steps, or
    /// saves it.
    fn supports_checkpoint(&self) -> bool {
        false
    }
    fn overrides_idler_contact(&self) -> bool {
        false
    }
    fn overrides_wheel_contact(&self) -> bool {
        false
    }
    fn overrides_ground_contact(&self) -> bool {
        false
    }
    /// `ComputeIdlerContactForce`: the force on the shoe from an idler (body A).
    fn idler_contact_force(
        &mut self,
        _collision: &Collision,
        _bodies: [&ContactBody; 2],
    ) -> Option<Vec3> {
        None
    }
    /// `ComputeWheelContactForce`: the force on the shoe from a road wheel (body A).
    fn wheel_contact_force(
        &mut self,
        _collision: &Collision,
        _bodies: [&ContactBody; 2],
    ) -> Option<Vec3> {
        None
    }
    /// `ComputeGroundContactForce`: the force on the shoe from the ground (body A).
    fn ground_contact_force(
        &mut self,
        _collision: &Collision,
        _bodies: [&ContactBody; 2],
    ) -> Option<Vec3> {
        None
    }
}

/// `ChTrackCustomContact::ApplyForces`: the loads of the collisions kept by a
/// [TrackCollisionManager] (see [TrackCollisionManager::collisions]), in the order
/// idlers, road wheels, ground. Each collision gives the opposite force on
/// body A at its point, then the force on the shoe at its point; a fixed ground
/// body gets no load. `bodies` holds the state of each body by index. `None` when
/// a collision names a body without a state, a needed force method returns `None`
/// or a force is not finite.
pub fn custom_contact_forces(
    collisions: [&[Collision]; 3],
    contact: &mut dyn TrackCustomContact,
    bodies: &[ContactBody],
) -> Option<Vec<BodyForce>> {
    let mut loads = Vec::new();
    let [idler, wheel, ground] = collisions;
    let kinds: [(bool, &[Collision], u8); 3] = [
        (contact.overrides_idler_contact(), idler, 0),
        (contact.overrides_wheel_contact(), wheel, 1),
        (contact.overrides_ground_contact(), ground, 2),
    ];
    for (enabled, list, kind) in kinds {
        if !enabled {
            continue;
        }
        for c in list {
            let pair = [bodies.get(c.body_a)?, bodies.get(c.body_b)?];
            let force = match kind {
                0 => contact.idler_contact_force(c, pair),
                1 => contact.wheel_contact_force(c, pair),
                _ => contact.ground_contact_force(c, pair),
            }
            .filter(|f| f.x.is_finite() && f.y.is_finite() && f.z.is_finite())?;
            if kind != 2 || !pair[0].fixed {
                loads.push(BodyForce {
                    body: c.body_a,
                    force: -force,
                    point: c.point_a,
                });
            }
            loads.push(BodyForce {
                body: c.body_b,
                force,
                point: c.point_b,
            });
        }
    }
    Some(loads)
}

/// One step of a [System] with a custom contact, as `ChTrackedVehicle::EnableCustomContact`
/// sets it up: the collision manager, registered as the narrow-phase callback, keeps
/// the collisions of shoes with idlers, road wheels and the ground; the custom
/// contact then applies its forces (see [custom_contact_forces]) to both bodies, at
/// the two points of each collision, for this step; the kept collisions make no
/// contact in the solver. `tags` holds the part tag ([part_tag]) of each body of
/// the system. The manager is reset first, as `ChTrackedVehicle::Synchronize` does,
/// and holds the kept collisions after the call. Returns the loads.
///
/// The collision normal is turned into the frame of the other body with its
/// center-of-mass orientation, the frame of a `ChBody`.
///
/// Differences from Chrono:
/// * Collision detection runs twice: once on a copy of the system, to give the
///   custom contact its collisions before the step, and once in the step. Both see
///   the same poses.
/// * The registered broad-phase and narrow-phase callbacks of the system do not run
///   in this step. Chrono replaces the narrow-phase callback with the manager.
///
/// On an error (a tag count other than the body count, a rejected force, or an
/// error of the step) the system, the manager lists aside, is unchanged.
pub fn step_with_custom_contact(
    system: &mut System,
    dt: f64,
    tags: &[u16],
    manager: &mut TrackCollisionManager,
    contact: &mut dyn TrackCustomContact,
) -> Result<Vec<BodyForce>, Error> {
    let bodies = system.bodies();
    if tags.len() != bodies.len() {
        return Err(Error::InvalidBody);
    }
    manager.reset();
    // Detection only: stop the step of the copy once the contacts are known.
    let mut probe = system.clone();
    let mut detected = None;
    let result = probe.step_selected(
        dt,
        |_| {},
        None,
        |hits, _, _| {
            detected = Some(hits.clone());
            Err(Error::InvalidStep)
        },
    );
    let Some(hits) = detected else {
        // The copy failed before its collision detection.
        return Err(result.err().unwrap_or(Error::InvalidStep));
    };
    let keep: Vec<bool> = hits
        .iter()
        .map(|hit| {
            let collision = Collision {
                body_a: hit.a,
                body_b: hit.b,
                point_a: hit.contact.point_a,
                point_b: hit.contact.point_b,
                normal: hit.contact.normal,
                distance: hit.contact.depth,
            };
            let rotations = [bodies[hit.a].orientation, bodies[hit.b].orientation];
            manager.on_narrowphase(&collision, [tags[hit.a], tags[hit.b]], rotations)
        })
        .collect();
    let states: Vec<ContactBody> = bodies.iter().map(ContactBody::of).collect();
    let loads =
        custom_contact_forces(manager.collisions(), contact, &states).ok_or(Error::InvalidBody)?;
    system.step_selected(
        dt,
        |next| {
            for load in &loads {
                next[load.body].apply_force_at(load.force, load.point);
            }
        },
        None,
        |next_hits, _, children| {
            // The step detects the same contacts as the copy.
            let same = next_hits.len() == hits.len()
                && next_hits
                    .iter()
                    .zip(&hits)
                    .all(|(n, h)| (n.a, n.b) == (h.a, h.b));
            if !same {
                return Err(Error::InvalidBody);
            }
            let mut decisions = keep.iter();
            crate::physics::retain_hits(next_hits, children, |_| decisions.next() == Some(&true));
            Ok(())
        },
    )?;
    Ok(loads)
}
