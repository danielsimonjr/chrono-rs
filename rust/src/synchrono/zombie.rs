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
//! - A description is refused when its zombie would pass the budget of a
//!   set of zombies ([MAX_ZOMBIE_BODIES] bodies, [MAX_ZOMBIE_MESH_BYTES]
//!   bytes of mesh names): the counts are 32-bit numbers from a peer, so a
//!   packet of a few hundred bytes could ask for millions of bodies. The C++
//!   code allocates what the counts ask.
//! - The SCM zombies of a set keep at most [MAX_ZOMBIE_NODES] node levels: a
//!   message with more new nodes is refused. The C++ terrain takes every node.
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

/// The most bodies of a set of zombies; an SCM or environment zombie counts
/// as one. Far above the Chrono vehicle models (an M113 has 2 x 63 track
/// shoes).
pub const MAX_ZOMBIE_BODIES: usize = 1 << 14;

/// The most bytes of mesh file names and names of a set of zombies.
pub const MAX_ZOMBIE_MESH_BYTES: usize = 1 << 22;

/// The most SCM node levels that the zombies of a set keep.
pub const MAX_ZOMBIE_NODES: usize = 1 << 17;

/// What a set of zombies holds: bodies (at least one per zombie), bytes of
/// mesh file names and names, and SCM node levels.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ZombieBudget {
    pub bodies: usize,
    pub mesh_bytes: usize,
    pub nodes: usize,
}

impl ZombieBudget {
    /// What `zombies` hold.
    pub fn of(zombies: &[Zombie]) -> Self {
        let mut used = Self::default();
        for z in zombies {
            used.bodies += z.bodies.len().max(1);
            used.nodes += z.nodes.len();
            for m in z.bodies.iter().flat_map(|b| &b.meshes) {
                used.mesh_bytes += m.file.len() + m.name.len();
            }
        }
        used
    }

    /// The sum, or `None` when it passes a limit.
    fn add(self, bodies: usize, mesh_bytes: usize) -> Option<Self> {
        let sum = Self {
            bodies: self.bodies.checked_add(bodies)?,
            mesh_bytes: self.mesh_bytes.checked_add(mesh_bytes)?,
            nodes: self.nodes,
        };
        (sum.bodies <= MAX_ZOMBIE_BODIES && sum.mesh_bytes <= MAX_ZOMBIE_MESH_BYTES).then_some(sum)
    }
}

/// An upper bound of the mesh bytes of one mesh: the file and its stem.
fn mesh_bytes(file: &str) -> usize {
    2 * file.len()
}

/// The bodies and an upper bound of the mesh bytes that the description
/// asks for, before anything is allocated.
fn need(payload: &Payload) -> Result<(usize, usize), ManagerError> {
    let bad = ManagerError::InvalidDescription;
    // n bodies with `bytes` mesh bytes each, added to (bodies, total).
    let list = |(bodies, total): (usize, usize), n: i32, bytes: usize| {
        let n = count(n)?;
        Ok::<_, ManagerError>((
            bodies + n,
            total
                .checked_add(n.checked_mul(bytes).ok_or(bad.clone())?)
                .ok_or(bad.clone())?,
        ))
    };
    match payload {
        Payload::WheeledDescription(d) => list(
            (1, mesh_bytes(&d.chassis_vis_file)),
            d.num_wheels,
            mesh_bytes(&d.wheel_vis_file) + mesh_bytes(&d.tire_vis_file),
        ),
        Payload::TrackedDescription(d) => {
            let pair = |l: &str, r: &str| mesh_bytes(l).max(mesh_bytes(r));
            let n = list(
                (1, mesh_bytes(&d.chassis_vis_file)),
                d.num_track_shoes,
                mesh_bytes(&d.track_shoe_vis_file),
            )?;
            let n = list(
                n,
                d.num_sprockets,
                pair(&d.left_sprocket_vis_file, &d.right_sprocket_vis_file),
            )?;
            let n = list(
                n,
                d.num_idlers,
                pair(&d.left_idler_vis_file, &d.right_idler_vis_file),
            )?;
            list(
                n,
                d.num_road_wheels,
                pair(&d.left_road_wheel_vis_file, &d.right_road_wheel_vis_file),
            )
        }
        Payload::CopterDescription(d) => list(
            (1, mesh_bytes(&d.chassis_vis_file)),
            d.num_props,
            mesh_bytes(&d.propeller_vis_file),
        ),
        _ => Ok((1, 0)),
    }
}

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
    /// SynAgentFactory::CreateAgent, SetKey and InitializeZombie: a zombie
    /// alone, within the budget of a set of zombies.
    pub fn create(description: &Envelope) -> Result<Self, ManagerError> {
        Self::create_within(description, &mut ZombieBudget::default())
    }

    /// [create](Self::create) as one more zombie of a set that holds `used`.
    /// A description that would pass [MAX_ZOMBIE_BODIES] or
    /// [MAX_ZOMBIE_MESH_BYTES] is refused before anything is allocated, and
    /// `used` is unchanged; else `used` takes the new zombie.
    pub fn create_within(
        description: &Envelope,
        used: &mut ZombieBudget,
    ) -> Result<Self, ManagerError> {
        let (bodies, bytes) = need(&description.payload)?;
        let total = used
            .add(bodies, bytes)
            .ok_or(ManagerError::InvalidDescription)?;
        let zombie = Self::build(description)?;
        // The exact sum: stems can be shorter than their files.
        *used = ZombieBudget::of(std::slice::from_ref(&zombie))
            .add(used.bodies, used.mesh_bytes)
            .unwrap_or(total);
        Ok(zombie)
    }

    fn build(description: &Envelope) -> Result<Self, ManagerError> {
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
    /// The zombie alone counts against [MAX_ZOMBIE_NODES].
    pub fn synchronize(&mut self, message: &Envelope) -> bool {
        let mut used = ZombieBudget::of(std::slice::from_ref(self));
        self.synchronize_within(message, &mut used)
    }

    /// [synchronize](Self::synchronize) as one zombie of a set that holds
    /// `used`: an SCM message is refused, with the zombie unchanged, when its
    /// new nodes would take the set past [MAX_ZOMBIE_NODES].
    pub fn synchronize_within(&mut self, message: &Envelope, used: &mut ZombieBudget) -> bool {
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
                let fresh: std::collections::BTreeSet<(i32, i32)> = (s.nodes.iter())
                    .map(|n| (n.x, n.y))
                    .filter(|k| !self.nodes.contains_key(k))
                    .collect();
                let total = used.nodes.saturating_add(fresh.len());
                if total > MAX_ZOMBIE_NODES {
                    return false;
                }
                used.nodes = total;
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
    use super::super::messages::{
        NodeLevel, ScmState, TrackedDescription, TrackedState, WheeledDescription, WheeledState,
    };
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
    fn non_finite_states_are_refused() {
        let d = WheeledDescription {
            num_wheels: 4,
            ..WheeledDescription::default()
        };
        let mut z = Zombie::create(&envelope(Payload::WheeledDescription(d))).unwrap();
        let mirrored: Vec<bool> = z.part(ZombiePart::Wheel).map(|b| b.mirrored).collect();
        assert_eq!(mirrored, [false, true, false, true]);
        let mut pose = Pose::default();
        pose.rot[0] = 1.;
        let mut state = WheeledState {
            chassis: pose,
            wheels: vec![pose; 4],
            ..WheeledState::default()
        };
        state.wheels[3].pos[1] = f64::NAN;
        let before = z.clone();
        assert!(!z.synchronize(&envelope(Payload::WheeledState(state.clone()))));
        state.wheels[3].pos[1] = 0.;
        state.chassis.rot[2] = f64::INFINITY;
        assert!(!z.synchronize(&envelope(Payload::WheeledState(state))));
        assert_eq!(z, before);
        let mut scm = Zombie::create(&envelope(Payload::Scm(ScmState::default()))).unwrap();
        let level = |level| NodeLevel { x: 1, y: 2, level };
        let nodes = |n: Vec<NodeLevel>| Payload::Scm(ScmState { time: 0., nodes: n });
        assert!(scm.synchronize(&envelope(nodes(vec![level(0.5)]))));
        assert!(!scm.synchronize(&envelope(nodes(vec![level(-1.), level(f64::NAN)]))));
        assert_eq!(scm.nodes.get(&(1, 2)), Some(&0.5));
    }

    #[test]
    fn scm_levels_stay_bounded() {
        let mut scm = Zombie::create(&envelope(Payload::Scm(ScmState::default()))).unwrap();
        let nodes = |from: i32, n: i32| {
            envelope(Payload::Scm(ScmState {
                time: 0.,
                nodes: (from..from + n)
                    .map(|x| NodeLevel {
                        x,
                        y: 0,
                        level: 0.25,
                    })
                    .collect(),
            }))
        };
        // Fresh nodes in every message: the levels stop at the budget.
        let accepted = (0..4)
            .filter(|&k| scm.synchronize(&nodes(k * 100_000, 100_000)))
            .count();
        assert!(
            scm.nodes.len() <= MAX_ZOMBIE_NODES,
            "{} nodes",
            scm.nodes.len()
        );
        assert_eq!(accepted, 1);
        let mut used = ZombieBudget::of(std::slice::from_ref(&scm));
        assert_eq!(used.nodes, 100_000);
        assert!(scm.synchronize_within(&nodes(100_000, 31_072), &mut used));
        assert_eq!(used.nodes, MAX_ZOMBIE_NODES);
        // At the budget, known nodes take new levels and a new node is refused.
        let before = scm.clone();
        assert!(!scm.synchronize(&nodes(131_071, 2)));
        assert_eq!(scm, before);
        assert!(scm.synchronize(&nodes(0, 5)));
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

    #[test]
    fn a_small_description_cannot_make_a_huge_zombie() {
        // 1852 bytes on the wire: 262145 bodies with 200-byte mesh names
        // took 167 MiB before the budget.
        let name = "x".repeat(200);
        let d = TrackedDescription {
            track_shoe_vis_file: name.clone(),
            left_road_wheel_vis_file: name.clone(),
            right_road_wheel_vis_file: name,
            num_track_shoes: 65536,
            num_sprockets: 65536,
            num_idlers: 65536,
            num_road_wheels: 65536,
            ..TrackedDescription::default()
        };
        let packet = super::super::messages::encode_buffer(&[envelope(
            Payload::TrackedDescription(d.clone()),
        )])
        .unwrap();
        assert!(packet.len() < 2000);
        assert_eq!(
            Zombie::create(&envelope(Payload::TrackedDescription(d))),
            Err(ManagerError::InvalidDescription)
        );
        // A set: each zombie counts, the one that passes the budget is refused
        // and the budget is unchanged.
        let wheels = |n| {
            envelope(Payload::WheeledDescription(WheeledDescription {
                wheel_vis_file: "w.obj".into(),
                num_wheels: n,
                ..WheeledDescription::default()
            }))
        };
        let mut used = ZombieBudget::default();
        let a = Zombie::create_within(&wheels(MAX_ZOMBIE_BODIES as i32 - 10), &mut used).unwrap();
        assert_eq!(used, ZombieBudget::of(std::slice::from_ref(&a)));
        assert_eq!(used.bodies, MAX_ZOMBIE_BODIES - 9);
        let before = used;
        assert!(Zombie::create_within(&wheels(9), &mut used).is_err());
        assert_eq!(used, before);
        assert!(Zombie::create_within(&wheels(8), &mut used).is_ok());
        assert_eq!(used.bodies, MAX_ZOMBIE_BODIES);
    }
}
