//! Zombies: the stand-ins for the agents of other nodes. [Zombie::create] is
//! SynAgentFactory::CreateAgent followed by InitializeZombie, and
//! [Zombie::synchronize] is SynchronizeZombie, for SynWheeledVehicleAgent,
//! SynTrackedVehicleAgent, SynCopterAgent, SynSCMTerrainAgent and
//! SynEnvironmentAgent. The visualization is plain data: each [ZombieBody]
//! names its meshes and holds the absolute frames of its reference and its
//! centre of mass, in metres, that the C++ zombie body has after the last
//! state message.
//!
//! - Vehicle chassis are ChBodyAuxRef bodies with the centre of mass 0.2 m
//!   below the reference ([CHASSIS_COM_OFFSET]); SetFrameRefToAbs takes the
//!   pose of the message (its velocities and accelerations are not used).
//!   Wheels, track shoes, sprockets, idlers and road wheels have no offset.
//! - Copter bodies are ChBody bodies placed by SetCoordsys.
//! - Odd wheels (right side) carry meshes turned 180 degrees about Z
//!   ([ZombieBody::mirrored]).
//! - Sprockets, idlers and road wheels pair a left mesh at index `i` with a
//!   right mesh at index `n - 1 - i`.
//! - An SCM zombie accumulates the node levels of the messages, as
//!   SCMTerrain::SetModifiedNodes does on the terrain the zombie shares.
//!
//! Differences from the C++ classes:
//! - For an odd number of sprockets, idlers or road wheels the C++ code
//!   leaves the middle body empty (a null pointer that SynchronizeZombie then
//!   dereferences). Here it is a body without meshes that follows its state.
//! - A state message with more parts than the description is refused and
//!   changes nothing; the C++ code writes past the end of its body lists.
//! - A negative count in a description is refused; the C++ code throws from
//!   `std::vector::resize`.
use super::manager::ManagerError;
use super::messages::{AgentKey, Envelope, Payload, Pose};
use crate::math::{Frame, Quat, Vec3};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZombieKind {
    Wheeled,
    Tracked,
    Copter,
    Scm,
    Environment,
}

/// The role of a zombie body, in the order of the C++ body lists.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZombiePart {
    Chassis,
    Wheel,
    TrackShoe,
    Sprocket,
    Idler,
    RoadWheel,
    Propeller,
}

/// The centre of mass of a vehicle chassis zombie in its reference frame, in metres.
pub const CHASSIS_COM_OFFSET: Vec3 = Vec3::new(0., 0., -0.2);

/// The most bodies of one zombie list.
pub const MAX_ZOMBIE_PARTS: usize = 1 << 16;

/// A visual mesh: the file as the description names it (relative to the
/// vehicle data directory for vehicles, to the Chrono data directory for
/// copters) and its name, the file stem.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ZombieMesh {
    pub file: String,
    pub name: String,
}

impl ZombieMesh {
    /// CreateMeshZombieComponent: the name is `std::filesystem::path::stem`.
    pub fn new(file: &str) -> Self {
        let name = std::path::Path::new(file)
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        Self {
            file: file.to_owned(),
            name,
        }
    }
}

/// A body that InitializeZombie adds to the system.
#[derive(Clone, Debug, PartialEq)]
pub struct ZombieBody {
    pub part: ZombiePart,
    /// The position in the list of its part.
    pub index: usize,
    /// No meshes for the middle body of an odd pair list.
    pub meshes: Vec<ZombieMesh>,
    /// The meshes are turned 180 degrees about Z (odd wheels).
    pub mirrored: bool,
    /// The centre of mass in the reference frame.
    pub com_offset: Vec3,
    /// The absolute reference frame.
    pub reference: Frame,
    /// The absolute frame of the centre of mass.
    pub com: Frame,
}

impl ZombieBody {
    fn new(part: ZombiePart, index: usize, meshes: Vec<ZombieMesh>, com_offset: Vec3) -> Self {
        let mut body = Self {
            part,
            index,
            meshes,
            mirrored: false,
            com_offset,
            reference: Frame::IDENTITY,
            com: Frame::IDENTITY,
        };
        body.place(Frame::IDENTITY);
        body
    }

    /// SetFrameRefToAbs (ChBodyAuxRef) or SetCoordsys (ChBody): the COM frame
    /// is placed from the reference, then the reference is computed back
    /// from the COM frame.
    fn place(&mut self, reference: Frame) {
        let offset = |v: Vec3| Frame {
            position: v,
            rotation: Quat::IDENTITY,
        };
        self.com = reference * offset(self.com_offset);
        self.reference = self.com * offset(-self.com_offset);
    }
}

fn count(n: i32) -> Result<usize, ManagerError> {
    usize::try_from(n)
        .ok()
        .filter(|&n| n <= MAX_ZOMBIE_PARTS)
        .ok_or(ManagerError::InvalidDescription)
}

fn single(part: ZombiePart, n: i32, file: &str) -> Result<Vec<ZombieBody>, ManagerError> {
    Ok((0..count(n)?)
        .map(|i| ZombieBody::new(part, i, vec![ZombieMesh::new(file)], Vec3::ZERO))
        .collect())
}

/// AddMeshToVector(left, right, list): left at `i`, right at `n - 1 - i`.
fn pairs(
    part: ZombiePart,
    n: i32,
    left: &str,
    right: &str,
) -> Result<Vec<ZombieBody>, ManagerError> {
    let n = count(n)?;
    Ok((0..n)
        .map(|i| {
            let meshes = if 2 * i + 1 == n {
                Vec::new()
            } else if i < n / 2 {
                vec![ZombieMesh::new(left)]
            } else {
                vec![ZombieMesh::new(right)]
            };
            ZombieBody::new(part, i, meshes, Vec3::ZERO)
        })
        .collect())
}

fn frame(p: &Pose) -> Option<Frame> {
    let frame = Frame {
        position: Vec3::new(p.pos[0], p.pos[1], p.pos[2]),
        rotation: Quat::new(p.rot[0], p.rot[1], p.rot[2], p.rot[3]),
    };
    (frame.position.is_finite() && frame.rotation.is_finite()).then_some(frame)
}

/// The stand-in for an agent of another node, made from its description.
#[derive(Clone, Debug, PartialEq)]
pub struct Zombie {
    pub key: AgentKey,
    pub kind: ZombieKind,
    pub description: Payload,
    /// The last state message of a matching kind (SynchronizeZombie).
    pub state: Option<Payload>,
    /// The bodies of InitializeZombie: the chassis, then each list of the
    /// description in C++ order.
    pub bodies: Vec<ZombieBody>,
    /// SCM: the level in metres of every node that a message has set.
    pub nodes: BTreeMap<(i32, i32), f64>,
}

impl Zombie {
    /// SynAgentFactory::CreateAgent, SetKey and InitializeZombie.
    pub fn create(description: &Envelope) -> Result<Self, ManagerError> {
        use ZombiePart::*;
        let chassis =
            |file: &str, offset| ZombieBody::new(Chassis, 0, vec![ZombieMesh::new(file)], offset);
        let (kind, bodies) = match &description.payload {
            Payload::WheeledDescription(d) => {
                let mut bodies = vec![chassis(&d.chassis_vis_file, CHASSIS_COM_OFFSET)];
                for i in 0..count(d.num_wheels)? {
                    let meshes = vec![
                        ZombieMesh::new(&d.wheel_vis_file),
                        ZombieMesh::new(&d.tire_vis_file),
                    ];
                    let mut wheel = ZombieBody::new(Wheel, i, meshes, Vec3::ZERO);
                    wheel.mirrored = i % 2 == 1;
                    bodies.push(wheel);
                }
                (ZombieKind::Wheeled, bodies)
            }
            Payload::TrackedDescription(d) => {
                let mut bodies = vec![chassis(&d.chassis_vis_file, CHASSIS_COM_OFFSET)];
                bodies.extend(single(
                    TrackShoe,
                    d.num_track_shoes,
                    &d.track_shoe_vis_file,
                )?);
                bodies.extend(pairs(
                    Sprocket,
                    d.num_sprockets,
                    &d.left_sprocket_vis_file,
                    &d.right_sprocket_vis_file,
                )?);
                bodies.extend(pairs(
                    Idler,
                    d.num_idlers,
                    &d.left_idler_vis_file,
                    &d.right_idler_vis_file,
                )?);
                bodies.extend(pairs(
                    RoadWheel,
                    d.num_road_wheels,
                    &d.left_road_wheel_vis_file,
                    &d.right_road_wheel_vis_file,
                )?);
                (ZombieKind::Tracked, bodies)
            }
            Payload::CopterDescription(d) => {
                let mut bodies = vec![chassis(&d.chassis_vis_file, Vec3::ZERO)];
                bodies.extend(single(Propeller, d.num_props, &d.propeller_vis_file)?);
                (ZombieKind::Copter, bodies)
            }
            Payload::Scm(_) => (ZombieKind::Scm, Vec::new()),
            Payload::Environment(_) | Payload::EnvironmentDescription => {
                (ZombieKind::Environment, Vec::new())
            }
            _ => return Err(ManagerError::Unsupported),
        };
        Ok(Self {
            key: description.source,
            kind,
            description: description.payload.clone(),
            state: None,
            bodies,
            nodes: BTreeMap::new(),
        })
    }

    /// The bodies of one part, in list order.
    pub fn part(&self, part: ZombiePart) -> impl Iterator<Item = &ZombieBody> {
        self.bodies.iter().filter(move |b| b.part == part)
    }

    /// SynchronizeZombie: only a state message of the kind of the zombie
    /// changes it. Each list moves as many bodies as the message has poses.
    /// Returns false, with the zombie unchanged, for a message of another
    /// kind, with more poses than bodies or with a non-finite pose.
    pub fn synchronize(&mut self, message: &Envelope) -> bool {
        use ZombiePart::*;
        let lists: Vec<(ZombiePart, &[Pose])> = match (self.kind, &message.payload) {
            (ZombieKind::Wheeled, Payload::WheeledState(s)) => {
                vec![
                    (Chassis, std::slice::from_ref(&s.chassis)),
                    (Wheel, &s.wheels),
                ]
            }
            (ZombieKind::Tracked, Payload::TrackedState(s)) => vec![
                (Chassis, std::slice::from_ref(&s.chassis)),
                (TrackShoe, &s.track_shoes),
                (Sprocket, &s.sprockets),
                (Idler, &s.idlers),
                (RoadWheel, &s.road_wheels),
            ],
            (ZombieKind::Copter, Payload::CopterState(s)) => {
                vec![
                    (Chassis, std::slice::from_ref(&s.chassis)),
                    (Propeller, &s.propellers),
                ]
            }
            (ZombieKind::Scm, Payload::Scm(s)) => {
                if s.nodes.iter().any(|n| !n.level.is_finite()) {
                    return false;
                }
                for n in &s.nodes {
                    self.nodes.insert((n.x, n.y), n.level);
                }
                self.state = Some(message.payload.clone());
                return true;
            }
            (ZombieKind::Environment, Payload::Environment(_)) => {
                self.state = Some(message.payload.clone());
                return true;
            }
            _ => return false,
        };
        let mut placed = Vec::new();
        for (part, poses) in lists {
            let slots: Vec<usize> = (0..self.bodies.len())
                .filter(|&k| self.bodies[k].part == part)
                .collect();
            if poses.len() > slots.len() {
                return false;
            }
            for (pose, &k) in poses.iter().zip(&slots) {
                let Some(f) = frame(pose) else {
                    return false;
                };
                placed.push((k, f));
            }
        }
        for (k, f) in placed {
            self.bodies[k].place(f);
        }
        self.state = Some(message.payload.clone());
        true
    }
}

#[cfg(test)]
mod tests {
    use super::super::messages::{TrackedDescription, TrackedState, WheeledDescription};
    use super::*;

    fn envelope(payload: Payload) -> Envelope {
        Envelope {
            source: AgentKey::new(4, 2),
            destination: AgentKey::default(),
            payload,
        }
    }

    #[test]
    fn odd_pair_lists_keep_an_empty_middle_body() {
        let d = TrackedDescription {
            left_road_wheel_vis_file: "a/RW_L.obj".into(),
            right_road_wheel_vis_file: "RW_R.obj".into(),
            num_road_wheels: 5,
            ..TrackedDescription::default()
        };
        let mut z = Zombie::create(&envelope(Payload::TrackedDescription(d))).unwrap();
        let names: Vec<Vec<&str>> = z
            .part(ZombiePart::RoadWheel)
            .map(|b| b.meshes.iter().map(|m| m.name.as_str()).collect())
            .collect();
        assert_eq!(
            names,
            [
                vec!["RW_L"],
                vec!["RW_L"],
                vec![],
                vec!["RW_R"],
                vec!["RW_R"]
            ]
        );
        // The middle body follows its state, where C++ dereferences a null pointer.
        let mut pose = Pose::default();
        pose.rot[0] = 1.;
        pose.pos = [1., 2., 3.];
        let state = TrackedState {
            chassis: pose,
            road_wheels: vec![pose; 5],
            ..TrackedState::default()
        };
        assert!(z.synchronize(&envelope(Payload::TrackedState(state.clone()))));
        assert_eq!(
            z.part(ZombiePart::RoadWheel)
                .nth(2)
                .unwrap()
                .reference
                .position,
            Vec3::new(1., 2., 3.)
        );
        // Six road wheels for five bodies: refused, nothing moves.
        let before = z.clone();
        let mut more = state;
        more.road_wheels.push(pose);
        more.chassis.pos = [9.; 3];
        assert!(!z.synchronize(&envelope(Payload::TrackedState(more))));
        assert_eq!(z, before);
    }

    #[test]
    fn negative_counts_are_refused() {
        let d = WheeledDescription {
            num_wheels: -1,
            ..WheeledDescription::default()
        };
        assert_eq!(
            Zombie::create(&envelope(Payload::WheeledDescription(d))),
            Err(ManagerError::InvalidDescription)
        );
        assert_eq!(ZombieMesh::new("dir/a.tar.gz").name, "a.tar");
        assert_eq!(ZombieMesh::new("").name, "");
    }
}
