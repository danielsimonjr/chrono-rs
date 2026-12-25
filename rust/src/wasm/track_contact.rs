//! The contact managers of tracked vehicles: `ChTrackContactManager`,
//! `ChTrackCollisionManager` and the loads of `ChTrackCustomContact`. Each export
//! reads its numbers and returns numbers; zero numbers mean that the input was
//! rejected.
use super::geometry::{Input, INPUT};
use super::track_parts::MAX_OUTPUT;
use crate::driveline::track;
use crate::math::{Frame, Quat, Vec3};

/// Reads numbers in order.
struct Reader<'a>(&'a [f64]);

impl Reader<'_> {
    fn take(&mut self, count: usize) -> Option<&[f64]> {
        if count > self.0.len() {
            return None;
        }
        let (head, rest) = self.0.split_at(count);
        self.0 = rest;
        Some(head)
    }
    fn number(&mut self) -> Option<f64> {
        self.take(1).map(|v| v[0])
    }
    /// A whole number in [0, limit].
    fn count(&mut self, limit: usize) -> Option<usize> {
        let v = self.number()?;
        (v >= 0. && v.fract() == 0. && v <= limit as f64).then_some(v as usize)
    }
    /// A count of items of `width` numbers each that the rest of the input can hold.
    fn items(&mut self, width: usize) -> Option<usize> {
        let limit = (self.0.len().saturating_sub(1)) / width;
        self.count(limit)
    }
    /// A body index below `bodies`, or `None` for -1.
    fn body(&mut self, bodies: usize) -> Option<Option<usize>> {
        let v = self.number()?;
        if v == -1. {
            return Some(None);
        }
        (v >= 0. && v.fract() == 0. && v < bodies as f64).then_some(Some(v as usize))
    }
    fn vec(&mut self) -> Option<Vec3> {
        self.take(3).map(|v| Vec3::new(v[0], v[1], v[2]))
    }
    fn done(&self) -> bool {
        self.0.is_empty()
    }
}

fn collision(r: &mut Reader, bodies: usize) -> Option<track::Collision> {
    Some(track::Collision {
        body_a: r.body(bodies)??,
        body_b: r.body(bodies)??,
        point_a: r.vec()?,
        point_b: r.vec()?,
        normal: r.vec()?,
        distance: r.number()?,
    })
}

fn push_collision(out: &mut Vec<f64>, c: &track::Collision) {
    out.extend([c.body_a as f64, c.body_b as f64]);
    for v in [c.point_a, c.point_b, c.normal] {
        out.extend([v.x, v.y, v.z]);
    }
    out.push(c.distance);
}

/// Run a [track::TrackContactManager] over a series of steps. The numbers are:
/// the mode (0 vehicle, 1 rig with the left track, 2 rig with the right track),
/// 1 for the sprocket torque of the C++ code
/// ([track::TrackContactManager::compiled_quirks]) or 0, the left and right
/// monitored shoe indices, 1 to collect rows or 0, 1 to render the normals or 0, 1 to render
/// the forces or 0 and their scale in m/N, the body
/// count and the frame of each body (position xyz and rotation e0 e1 e2 e3), the
/// chassis, left and right sprocket gears and left and right idler wheels (-1
/// for none), the left and right shoe counts and the shoe bodies, and then per
/// step the flags added before it, the time, the contact count and per contact
/// body A, body B, point A xyz, point B xyz, the plane axes X, Y, Z, the distance,
/// the force xyz and the torque xyz.
///
/// Returns per step: the flags, `in_contact` for NONE, the 11 flags and ALL, the
/// sprocket resistive torque of the left and right sides (NaN for a side without
/// a sprocket), the counts of the 7 lists, the length of the row written at the
/// step (0 for none), the row, the count of segments of
/// [track::TrackContactManager::render_segments] and per segment its two ends and
/// its color. The last number is 1 plus the length in bytes of the text of
/// [track::TrackContactManager::write_contacts] after the steps, which is left in
/// the input buffer, or 0 without a text.
#[no_mangle]
pub extern "C" fn track_contact_manager() -> usize {
    let input = Input::take();
    run_contact_manager(&input).map_or(0, |out| input.publish_within(out, MAX_OUTPUT))
}

const FLAGS: [u32; 13] = [
    track::flag::NONE,
    track::flag::CHASSIS,
    track::flag::SPROCKET_LEFT,
    track::flag::SPROCKET_RIGHT,
    track::flag::IDLER_LEFT,
    track::flag::IDLER_RIGHT,
    track::flag::WHEELS_LEFT,
    track::flag::WHEELS_RIGHT,
    track::flag::SHOES_LEFT,
    track::flag::SHOES_RIGHT,
    track::flag::ROLLERS_LEFT,
    track::flag::ROLLERS_RIGHT,
    track::flag::ALL,
];

const PARTS: [track::MonitoredPart; 7] = [
    track::MonitoredPart::Chassis,
    track::MonitoredPart::SprocketLeft,
    track::MonitoredPart::SprocketRight,
    track::MonitoredPart::IdlerLeft,
    track::MonitoredPart::IdlerRight,
    track::MonitoredPart::ShoeLeft,
    track::MonitoredPart::ShoeRight,
];

fn run_contact_manager(input: &[f64]) -> Option<Vec<f64>> {
    let mut r = Reader(input);
    let mode = r.count(2)?;
    let mut manager = track::TrackContactManager::new();
    manager.compiled_quirks = r.count(1)? == 1;
    for side in 0..2 {
        manager.set_track_shoe_index(side, r.count(1 << 30)?)?;
    }
    manager.set_contact_collection(r.count(1)? == 1);
    manager.set_render_normals(r.count(1)? == 1);
    let forces = r.count(1)? == 1;
    manager.set_render_forces(forces, r.number()?)?;
    let bodies = r.count(1 << 20)?;
    let frames = (0..bodies)
        .map(|_| {
            let v = r.take(7)?;
            Some(Frame {
                position: Vec3::new(v[0], v[1], v[2]),
                rotation: Quat::new(v[3], v[4], v[5], v[6]),
            })
        })
        .collect::<Option<Vec<_>>>()?;
    let chassis = r.body(bodies)??;
    let sprocket = [r.body(bodies)?, r.body(bodies)?];
    let idler = [r.body(bodies)?, r.body(bodies)?];
    let counts = [r.count(bodies)?, r.count(bodies)?];
    let mut shoes = [Vec::new(), Vec::new()];
    for (side, count) in counts.into_iter().enumerate() {
        for _ in 0..count {
            shoes[side].push(r.body(bodies)??);
        }
    }
    let parts = track::TrackParts {
        chassis,
        sprocket,
        idler,
        shoes,
    };
    let mut out = Vec::new();
    while !r.done() {
        let add = r.number()?;
        if !(0. ..=f64::from(track::flag::ALL)).contains(&add) || add.fract() != 0. {
            return None;
        }
        manager.monitor_contacts(add as u32);
        let time = r.number()?;
        let count = r.items(24)?;
        let mut contacts = Vec::with_capacity(count);
        for _ in 0..count {
            contacts.push(track::ReportedContact {
                body_a: r.body(bodies)??,
                body_b: r.body(bodies)??,
                point_a: r.vec()?,
                point_b: r.vec()?,
                plane: [r.vec()?, r.vec()?, r.vec()?],
                distance: r.number()?,
                force: r.vec()?,
                torque: r.vec()?,
            });
        }
        let before = manager.rows().len();
        match mode {
            0 => manager.process_vehicle(time, &parts, &frames, &contacts)?,
            _ => manager.process_rig(mode - 1, time, &parts, &frames, &contacts)?,
        }
        out.push(f64::from(manager.flags()));
        out.extend(FLAGS.map(|f| f64::from(manager.in_contact(f))));
        for (side, gear) in sprocket.into_iter().enumerate() {
            let torque = gear
                .and_then(|gear| manager.sprocket_resistive_torque(side, frames[gear].position))
                .unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN));
            out.extend([torque.x, torque.y, torque.z]);
        }
        out.extend(PARTS.map(|p| manager.contacts(p).len() as f64));
        match manager.rows().get(before) {
            Some(row) => {
                out.push(row.len() as f64);
                out.extend(row);
            }
            None => out.push(0.),
        }
        let segments = manager.render_segments(&frames)?;
        out.push(segments.len() as f64);
        for s in segments {
            out.extend(s.ends.iter().flat_map(|p| [p.x, p.y, p.z]));
            out.extend(s.color.map(f64::from));
        }
        // A step of three numbers writes at least 29: bound the output as it grows.
        if out.len() > MAX_OUTPUT {
            return None;
        }
    }
    // The text of the rows goes to the input buffer, and its length plus 1 (0 for no text) ends the output.
    let text = manager.write_contacts();
    out.push(text.as_ref().map_or(0., |t| 1. + t.len() as f64));
    if out.len() > MAX_OUTPUT {
        return None;
    }
    INPUT.set(text.unwrap_or_default().into_bytes());
    Some(out)
}

/// Run a [track::TrackCollisionManager] over rounds of narrow-phase collisions.
/// The numbers are the idler, road wheel and ground flags (1 or 0), the body
/// count, per body its part tag and its rotation e0 e1 e2 e3, and then per round
/// the collision count and per collision body A, body B, point A xyz, point B
/// xyz, the normal xyz and the distance. The manager is reset before each round.
///
/// Returns per round: one 1 or 0 per collision for `on_narrowphase` (1: the
/// container makes the contact), the counts of the kept idler, road wheel and
/// ground collisions, and each kept collision in the input format, the shoe as
/// body B.
#[no_mangle]
pub extern "C" fn track_collision_manager() -> usize {
    let input = Input::take();
    run_collision_manager(&input).map_or(0, |out| input.publish_within(out, MAX_OUTPUT))
}

fn kinds(r: &mut Reader) -> Option<[bool; 3]> {
    Some([r.count(1)? == 1, r.count(1)? == 1, r.count(1)? == 1])
}

fn run_collision_manager(input: &[f64]) -> Option<Vec<f64>> {
    let mut r = Reader(input);
    let [idler, wheel, ground] = kinds(&mut r)?;
    let mut manager = track::TrackCollisionManager::new(idler, wheel, ground)?;
    let bodies = r.items(5)?;
    let mut tags = Vec::with_capacity(bodies);
    let mut rotations = Vec::with_capacity(bodies);
    for _ in 0..bodies {
        tags.push(u16::try_from(r.count(usize::from(u16::MAX))?).ok()?);
        let q = r.take(4)?;
        rotations.push(Quat::new(q[0], q[1], q[2], q[3]));
    }
    let mut out = Vec::new();
    while !r.done() {
        manager.reset();
        let count = r.items(12)?;
        for _ in 0..count {
            let c = collision(&mut r, bodies)?;
            let (a, b) = (c.body_a, c.body_b);
            let keep = manager.on_narrowphase(&c, [tags[a], tags[b]], [rotations[a], rotations[b]]);
            out.push(f64::from(keep));
        }
        let kept = manager.collisions();
        out.extend(kept.map(|list| list.len() as f64));
        for c in kept.into_iter().flatten() {
            push_collision(&mut out, c);
        }
        // A round of one number writes at least three: bound the output as it grows.
        if out.len() > MAX_OUTPUT {
            return None;
        }
    }
    Some(out)
}

/// A custom contact that serves given forces in call order.
struct Given {
    kinds: [bool; 3],
    forces: std::vec::IntoIter<Vec3>,
}

impl track::TrackCustomContact for Given {
    fn overrides_idler_contact(&self) -> bool {
        self.kinds[0]
    }
    fn overrides_wheel_contact(&self) -> bool {
        self.kinds[1]
    }
    fn overrides_ground_contact(&self) -> bool {
        self.kinds[2]
    }
    fn idler_contact_force(
        &mut self,
        _: &track::Collision,
        _: [&track::ContactBody; 2],
    ) -> Option<Vec3> {
        self.forces.next()
    }
    fn wheel_contact_force(
        &mut self,
        _: &track::Collision,
        _: [&track::ContactBody; 2],
    ) -> Option<Vec3> {
        self.forces.next()
    }
    fn ground_contact_force(
        &mut self,
        _: &track::Collision,
        _: [&track::ContactBody; 2],
    ) -> Option<Vec3> {
        self.forces.next()
    }
}

/// The loads of [track::custom_contact_forces]. The numbers are the idler, road
/// wheel and ground flags, the body count and a fixed flag per body, the counts
/// of kept idler, road wheel and ground collisions, each collision in the format
/// of [track_collision_manager], and then the force xyz on the shoe of each
/// collision of an enabled kind, in the same order. Returns the load count and
/// per load the body, the force xyz and the point xyz, and then 1 or 0 for
/// [track::TrackCustomContact::supports_checkpoint].
#[no_mangle]
pub extern "C" fn track_custom_contact_forces() -> usize {
    let input = Input::take();
    run_custom_forces(&input).map_or(0, |out| input.publish_within(out, MAX_OUTPUT))
}

fn run_custom_forces(input: &[f64]) -> Option<Vec<f64>> {
    let mut r = Reader(input);
    let kinds = kinds(&mut r)?;
    let bodies = r.items(1)?;
    let fixed = (0..bodies)
        .map(|_| Some(r.count(1)? == 1))
        .collect::<Option<Vec<_>>>()?;
    let counts = [r.items(12)?, r.items(12)?, r.items(12)?];
    let mut lists = [Vec::new(), Vec::new(), Vec::new()];
    for (list, count) in lists.iter_mut().zip(counts) {
        for _ in 0..count {
            list.push(collision(&mut r, bodies)?);
        }
    }
    let mut forces = Vec::new();
    while !r.done() {
        forces.push(r.vec()?);
    }
    let needed: usize = counts
        .iter()
        .zip(kinds)
        .filter(|(_, k)| *k)
        .map(|(c, _)| c)
        .sum();
    if forces.len() != needed {
        return None;
    }
    let mut contact = Given {
        kinds,
        forces: forces.into_iter(),
    };
    let collisions = [lists[0].as_slice(), &lists[1], &lists[2]];
    // The given forces do not read the body states: only the fixed flag matters.
    let states: Vec<track::ContactBody> = fixed
        .iter()
        .map(|&fixed| track::ContactBody {
            fixed,
            ..Default::default()
        })
        .collect();
    let loads = track::custom_contact_forces(collisions, &mut contact, &states)?;
    let mut out = vec![loads.len() as f64];
    out.extend(loads.iter().flat_map(|l| {
        [
            l.body as f64,
            l.force.x,
            l.force.y,
            l.force.z,
            l.point.x,
            l.point.y,
            l.point.z,
        ]
    }));
    out.push(f64::from(track::TrackCustomContact::supports_checkpoint(
        &contact,
    )));
    Some(out)
}
