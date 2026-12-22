// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChOutput and ChOutputASCII: per-frame and time-series text reports of the state
//! of a mechanism.
//!
//! The C++ writer reads bodies, shafts, links, springs, loads, motors and FEA nodes
//! from a `ChAssembly::Components` list. Here a [`Components`] value holds the same
//! numbers as plain records, so any model of the port (or a replay of a C++ run) can
//! fill it. [`AsciiOutput`] builds the text that ChOutputASCII streams. Numbers print
//! like `std::ostream << double` with the default precision of six significant digits,
//! vectors as `x  y  z` and quaternions as `e0  e1  e2  e3`, as the C++ `operator<<`.
//!
//! In [`Mode::Frames`] each [`AsciiOutput::write`] appends a block for the frame. In
//! [`Mode::Series`] the first write fixes the number of bodies, shafts, joints, TSDAs,
//! RSDAs, supported FEA nodes and channels; each write appends one sample to every
//! buffer and [`AsciiOutput::finish`] prints the buffers, as the C++ destructor does.
//! Series buffers hold the reference frame of a body: position, Cardan XYZ angles
//! (`ChQuaternion::GetCardanAnglesXYZ`, rad), linear velocity and angular velocity in
//! the parent frame.
//!
//! Differences from the C++ class, with the reason:
//! - A series write whose counts differ from the first write is rejected with the
//!   buffers unchanged. The C++ class indexes past its buffers (more items) or aborts
//!   in `ChAssertAlways` (other channel count).
//! - A series write with a body or node orientation that is not a unit quaternion is
//!   rejected, because its Cardan angles are undefined.
//! - The series block of a joint starts with `Joint` and the name with no space, and
//!   the frame time stamp ignores the frame number, as compiled.
//! - `WriteMarkers` is never called by `ChOutput::Write`; markers have no record here.
use crate::{
    cxx_text::stream,
    math::{Quat, Vec3},
};
use std::fmt::Write;

/// Organization of the output (`ChOutput::Mode`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// One block per frame (`FRAMES`).
    Frames,
    /// One buffer per component, printed at the end (`SERIES`).
    Series,
}

impl Mode {
    /// `ChOutput::GetModeAsString`.
    pub fn name(self) -> &'static str {
        match self {
            Self::Frames => "FRAMES",
            Self::Series => "SERIES",
        }
    }
}

/// `ChOutput::GetFormatAsString` for the formats of `ChOutput::Format`, numbered
/// in its declaration order: `ASCII` 0, `HDF5` 1, `NONE` 2. Other numbers have no name.
pub fn format_name(format: u32) -> Option<&'static str> {
    ["ASCII", "HDF5", "NONE"].get(format as usize).copied()
}

/// Path of the file that the C++ file constructor opens:
/// `out_dir/out_file_stem.MODE.txt`.
pub fn file_name(out_dir: &str, out_file_stem: &str, mode: Mode) -> String {
    format!("{out_dir}/{out_file_stem}.{}.txt", mode.name())
}

/// Identity of an output item: `ChObj::GetIdentifier` and `ChObj::GetName`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Item {
    pub id: i32,
    pub name: String,
}

/// Kinematics of a frame: position (m), rotation, velocity (m/s), angular velocity in
/// the parent frame (rad/s), acceleration (m/s²) and angular acceleration (rad/s²).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FrameState {
    pub pos: Vec3,
    pub rot: Quat,
    pub vel: Vec3,
    pub ang_vel: Vec3,
    pub acc: Vec3,
    pub ang_acc: Vec3,
}

/// A rigid body: its centre of mass frame and its reference frame
/// (`GetFrameRefToAbs`), which are the same for a `ChBody`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Body {
    pub item: Item,
    pub com: FrameState,
    pub reference: FrameState,
}

/// A `ChShaft`: angle or position, its first and second rates, and the applied load.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Shaft {
    pub item: Item,
    pub pos: f64,
    pub vel: f64,
    pub acc: f64,
    pub load: f64,
}

/// A `ChLink`: reaction force and torque on both bodies (`GetReaction1`,
/// `GetReaction2`, N and N·m) and the constraint violations.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Joint {
    pub item: Item,
    pub force1: Vec3,
    pub torque1: Vec3,
    pub force2: Vec3,
    pub torque2: Vec3,
    pub violations: Vec<f64>,
}

/// A `ChShaftsCouple`: names of both shafts, relative position, rate and second rate,
/// and the reactions on both shafts.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Couple {
    pub item: Item,
    pub shaft1: String,
    pub shaft2: String,
    pub rel_pos: f64,
    pub rel_vel: f64,
    pub rel_acc: f64,
    pub reaction1: f64,
    pub reaction2: f64,
}

/// A `ChLinkTSDA`: absolute end points (m), length (m), velocity (m/s) and force (N).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tsda {
    pub item: Item,
    pub point1: Vec3,
    pub point2: Vec3,
    pub length: f64,
    pub velocity: f64,
    pub force: f64,
}

/// A `ChLinkRSDA`: angle (rad), angular velocity (rad/s) and torque (N·m).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Rsda {
    pub item: Item,
    pub angle: f64,
    pub velocity: f64,
    pub torque: f64,
}

/// A `ChLoadBodyBody` (bushing): force (N) and torque (N·m).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BodyBodyLoad {
    pub item: Item,
    pub force: Vec3,
    pub torque: Vec3,
}

/// A linear or rotational motor: position (m or rad), its rate and the motor force
/// or torque (`GetMotorPos`, `GetMotorPosDt`, `GetMotorForce` and the rotational
/// counterparts).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Motor {
    pub item: Item,
    pub pos: f64,
    pub vel: f64,
    pub force: f64,
}

/// State of an FEA node (`ChOutput::MeshNodeState`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NodeState {
    /// A node type that the output does not support.
    Unsupported,
    /// `ChNodeFEAxyz`: position and velocity.
    Xyz { pos: Vec3, vel: Vec3 },
    /// `ChNodeFEAxyzD`: position, velocity and slope (`GetSlope1`).
    XyzD { pos: Vec3, vel: Vec3, slope: Vec3 },
    /// `ChNodeFEAxyzrot`: position, velocity, rotation and angular velocity in the
    /// parent frame.
    XyzRot {
        pos: Vec3,
        vel: Vec3,
        rot: Quat,
        ang_vel: Vec3,
    },
}

/// Selected nodes of one mesh (`ChAssembly::Components::MeshNodes`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshNodes {
    /// `ChMesh::GetName`.
    pub mesh_name: String,
    /// `ChMesh::GetIdentifier`, used when the name is empty.
    pub mesh_id: i32,
    /// Node identifiers and states.
    pub nodes: Vec<(u32, NodeState)>,
}

impl MeshNodes {
    /// `ChOutput::GetMeshOutputName`: the mesh name, or `mesh_<id>` when it is empty.
    pub fn output_name(&self) -> String {
        if self.mesh_name.is_empty() {
            format!("mesh_{}", self.mesh_id)
        } else {
            self.mesh_name.clone()
        }
    }
}

/// The items of one assembly, in the order of `ChAssembly::Components`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Components {
    pub bodies: Vec<Body>,
    pub shafts: Vec<Shaft>,
    pub joints: Vec<Joint>,
    pub couples: Vec<Couple>,
    pub bushings: Vec<BodyBodyLoad>,
    pub tsdas: Vec<Tsda>,
    pub rsdas: Vec<Rsda>,
    pub lin_motors: Vec<Motor>,
    pub rot_motors: Vec<Motor>,
    pub mesh_nodes: Vec<MeshNodes>,
}

/// A named scalar output channel (`ChOutput::Channel`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Channel {
    pub name: String,
    /// Informational units.
    pub units: String,
    pub value: f64,
}

#[derive(Default)]
struct Named {
    name: String,
    columns: Vec<Vec<f64>>,
}

struct NodeBuffer {
    mesh: String,
    id: u32,
    has_rot: bool,
    has_slope: bool,
    pos: Vec<f64>,
    vel: Vec<f64>,
    rot: Vec<f64>,
    ang_vel: Vec<f64>,
    slope: Vec<f64>,
}

#[derive(Default)]
struct Series {
    time: Vec<f64>,
    bodies: Vec<Named>,
    shafts: Vec<Named>,
    joints: Vec<Named>,
    tsdas: Vec<Named>,
    rsdas: Vec<Named>,
    nodes: Vec<NodeBuffer>,
    channels: Vec<(String, String, Vec<f64>)>,
}

/// ChOutputASCII: text output of a sequence of frames.
pub struct AsciiOutput {
    mode: Mode,
    text: String,
    series: Option<Series>,
}

fn v3(v: Vec3) -> String {
    format!("{}  {}  {}", stream(v.x), stream(v.y), stream(v.z))
}

fn q4(q: Quat) -> String {
    format!(
        "{}  {}  {}  {}",
        stream(q.w),
        stream(q.x),
        stream(q.y),
        stream(q.z)
    )
}

fn push3(column: &mut Vec<f64>, v: Vec3) {
    column.extend([v.x, v.y, v.z]);
}

fn supported(c: &Components) -> impl Iterator<Item = (String, u32, NodeState)> + '_ {
    c.mesh_nodes.iter().flat_map(|m| {
        let name = m.output_name();
        m.nodes
            .iter()
            .filter(|(_, s)| *s != NodeState::Unsupported)
            .map(move |&(id, s)| (name.clone(), id, s))
    })
}

impl AsciiOutput {
    /// An empty writer (the stream constructor).
    pub fn new(mode: Mode) -> Self {
        Self {
            mode,
            text: String::new(),
            series: None,
        }
    }

    /// The output mode.
    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// The text written so far. Series buffers appear only after [`Self::finish`].
    pub fn text(&self) -> &str {
        &self.text
    }

    /// Number of series samples (zero in frame mode).
    pub fn samples(&self) -> usize {
        self.series.as_ref().map_or(0, |s| s.time.len())
    }

    /// `ChOutput::Write`: one frame at `time` (s) for the components of several
    /// assemblies and a list of channels. `frame` is not printed.
    ///
    /// Returns `None` with the writer unchanged for a series write whose counts differ
    /// from the first write, or with a non-unit body or node rotation.
    pub fn write(
        &mut self,
        _frame: i32,
        time: f64,
        components: &[&Components],
        channels: &[Channel],
    ) -> Option<()> {
        match self.mode {
            Mode::Frames => {
                self.write_frame(time, components, channels);
                Some(())
            }
            Mode::Series => self.write_series(time, components, channels),
        }
    }

    fn write_frame(&mut self, time: f64, components: &[&Components], channels: &[Channel]) {
        let out = &mut self.text;
        let _ = write!(
            out,
            "=====================================\nTime: {}\n",
            stream(time)
        );
        let head = |out: &mut String, kind: &str, item: &Item| {
            let _ = writeln!(out, "{kind} {} '{}'", item.id, item.name);
        };
        for b in components.iter().flat_map(|c| &c.bodies) {
            head(out, "Body", &b.item);
            for (label, f) in [("COM", &b.com), ("REF", &b.reference)] {
                let _ = writeln!(out, "  {label} frame: {}  |  {}", v3(f.pos), q4(f.rot));
                let _ = writeln!(out, "  {label} vel:   {}  |  {}", v3(f.vel), v3(f.ang_vel));
                let _ = writeln!(out, "  {label} acc:   {}  |  {}", v3(f.acc), v3(f.ang_acc));
            }
        }
        for s in components.iter().flat_map(|c| &c.shafts) {
            head(out, "Shaft", &s.item);
            let (p, v, a) = (stream(s.pos), stream(s.vel), stream(s.acc));
            let _ = writeln!(out, "  POS/VEL/ACC: {p} {v} {a}");
            let _ = writeln!(out, "  LOAD:        {}", stream(s.load));
        }
        for j in components.iter().flat_map(|c| &c.joints) {
            head(out, "Joint", &j.item);
            let (f1, f2) = (v3(j.force1), v3(j.force2));
            let _ = writeln!(out, "  REACTION FORCE 1/2:  {f1}  |  {f2}");
            let (t1, t2) = (v3(j.torque1), v3(j.torque2));
            let _ = writeln!(out, "  REACTION TORQUE 1/2: {t1}  |  {t2}");
            out.push_str("  VIOLATIONS:      ");
            for &c in &j.violations {
                let _ = write!(out, "{} ", stream(c));
            }
            out.push('\n');
        }
        for c in components.iter().flat_map(|c| &c.couples) {
            head(out, "Couple", &c.item);
            let _ = writeln!(out, "  SHAFTS 1/2:      {} {}", c.shaft1, c.shaft2);
            let (p, v, a) = (stream(c.rel_pos), stream(c.rel_vel), stream(c.rel_acc));
            let _ = writeln!(out, "  REL POS/VEL/ACC: {p} {v} {a}");
            let (r1, r2) = (stream(c.reaction1), stream(c.reaction2));
            let _ = writeln!(out, "  REACTION 1/2:    {r1} {r2}");
        }
        for l in components.iter().flat_map(|c| &c.bushings) {
            head(out, "Body-body load", &l.item);
            let _ = writeln!(out, "  FORCE:  {}", v3(l.force));
            let _ = writeln!(out, "  TORQUE: {}", v3(l.torque));
        }
        for s in components.iter().flat_map(|c| &c.tsdas) {
            head(out, "TSDA", &s.item);
            let _ = writeln!(out, "  POINTS 1/2: {}  |  {}", v3(s.point1), v3(s.point2));
            let (l, v) = (stream(s.length), stream(s.velocity));
            let _ = writeln!(out, "  LEN/VEL:    {l} {v}");
            let _ = writeln!(out, "  FORCE:      {}", stream(s.force));
        }
        for s in components.iter().flat_map(|c| &c.rsdas) {
            head(out, "RSDA", &s.item);
            let (a, v) = (stream(s.angle), stream(s.velocity));
            let _ = writeln!(out, "  ANG/VEL: {a} {v}");
            let _ = writeln!(out, "  TORQUE:  {}", stream(s.torque));
        }
        for m in components.iter().flat_map(|c| &c.lin_motors) {
            head(out, "Lin motor", &m.item);
            let _ = writeln!(out, "  POS/VEL: {} {}", stream(m.pos), stream(m.vel));
            let _ = writeln!(out, "  FORCE:   {}", stream(m.force));
        }
        for m in components.iter().flat_map(|c| &c.rot_motors) {
            head(out, "Rot motor", &m.item);
            let _ = writeln!(out, "  ANG/VEL: {} {}", stream(m.pos), stream(m.vel));
            let _ = writeln!(out, "  TORQUE:  {}", stream(m.force));
        }
        for c in components.iter() {
            for (mesh, id, state) in supported(c) {
                let _ = writeln!(out, "FEA node {id} '{mesh}'");
                let (pos, vel) = match state {
                    NodeState::Xyz { pos, vel }
                    | NodeState::XyzD { pos, vel, .. }
                    | NodeState::XyzRot { pos, vel, .. } => (pos, vel),
                    NodeState::Unsupported => continue,
                };
                let _ = writeln!(out, "  POS/VEL:     {}  |  {}", v3(pos), v3(vel));
                if let NodeState::XyzRot { rot, ang_vel, .. } = state {
                    let _ = writeln!(out, "  ROT/ANG VEL: {}  |  {}", q4(rot), v3(ang_vel));
                }
                if let NodeState::XyzD { slope, .. } = state {
                    let _ = writeln!(out, "  SLOPE:       {}", v3(slope));
                }
            }
        }
        for c in channels {
            let _ = writeln!(out, "Channel {} [{}]: {}", c.name, c.units, stream(c.value));
        }
    }

    fn write_series(
        &mut self,
        time: f64,
        components: &[&Components],
        channels: &[Channel],
    ) -> Option<()> {
        let count = |f: fn(&Components) -> usize| components.iter().map(|c| f(c)).sum::<usize>();
        let nodes: Vec<_> = components.iter().flat_map(|c| supported(c)).collect();
        // Validate every input before touching the buffers.
        let mut angles = Vec::new();
        for b in components.iter().flat_map(|c| &c.bodies) {
            angles.push(b.reference.rot.cardan_xyz()?);
        }
        let mut node_angles = Vec::new();
        for (_, _, s) in &nodes {
            if let NodeState::XyzRot { rot, .. } = s {
                node_angles.push(rot.cardan_xyz()?);
            }
        }
        let fresh = self.series.is_none();
        let mut s = self.series.take().unwrap_or_else(|| {
            let named = |n: usize, columns: usize| {
                (0..n)
                    .map(|_| Named {
                        name: String::new(),
                        columns: vec![Vec::new(); columns],
                    })
                    .collect::<Vec<_>>()
            };
            Series {
                bodies: named(count(|c| c.bodies.len()), 4),
                shafts: named(count(|c| c.shafts.len()), 2),
                joints: named(count(|c| c.joints.len()), 4),
                tsdas: named(count(|c| c.tsdas.len()), 5),
                rsdas: named(count(|c| c.rsdas.len()), 3),
                nodes: nodes
                    .iter()
                    .map(|(mesh, id, state)| NodeBuffer {
                        mesh: mesh.clone(),
                        id: *id,
                        has_rot: matches!(state, NodeState::XyzRot { .. }),
                        has_slope: matches!(state, NodeState::XyzD { .. }),
                        pos: Vec::new(),
                        vel: Vec::new(),
                        rot: Vec::new(),
                        ang_vel: Vec::new(),
                        slope: Vec::new(),
                    })
                    .collect(),
                channels: channels
                    .iter()
                    .map(|c| (c.name.clone(), c.units.clone(), Vec::new()))
                    .collect(),
                ..Series::default()
            }
        });
        let same = s.bodies.len() == count(|c| c.bodies.len())
            && s.shafts.len() == count(|c| c.shafts.len())
            && s.joints.len() == count(|c| c.joints.len())
            && s.tsdas.len() == count(|c| c.tsdas.len())
            && s.rsdas.len() == count(|c| c.rsdas.len())
            && s.nodes.len() == nodes.len()
            && s.channels.len() == channels.len();
        if !same {
            if !fresh {
                self.series = Some(s);
            }
            return None;
        }
        for (buf, c) in s.channels.iter_mut().zip(channels) {
            buf.2.push(c.value);
        }
        s.time.push(time);
        let bodies = components.iter().flat_map(|c| &c.bodies);
        for ((buf, b), r) in s.bodies.iter_mut().zip(bodies).zip(angles) {
            let f = &b.reference;
            buf.name.clone_from(&b.item.name);
            push3(&mut buf.columns[0], f.pos);
            push3(&mut buf.columns[1], r);
            push3(&mut buf.columns[2], f.vel);
            push3(&mut buf.columns[3], f.ang_vel);
        }
        for (buf, x) in s
            .shafts
            .iter_mut()
            .zip(components.iter().flat_map(|c| &c.shafts))
        {
            buf.name.clone_from(&x.item.name);
            buf.columns[0].push(x.pos);
            buf.columns[1].push(x.vel);
        }
        for (buf, j) in s
            .joints
            .iter_mut()
            .zip(components.iter().flat_map(|c| &c.joints))
        {
            buf.name.clone_from(&j.item.name);
            for (column, v) in buf
                .columns
                .iter_mut()
                .zip([j.force1, j.torque1, j.force2, j.torque2])
            {
                push3(column, v);
            }
        }
        for (buf, t) in s
            .tsdas
            .iter_mut()
            .zip(components.iter().flat_map(|c| &c.tsdas))
        {
            buf.name.clone_from(&t.item.name);
            push3(&mut buf.columns[0], t.point1);
            push3(&mut buf.columns[1], t.point2);
            buf.columns[2].push(t.length);
            buf.columns[3].push(t.velocity);
            buf.columns[4].push(t.force);
        }
        for (buf, r) in s
            .rsdas
            .iter_mut()
            .zip(components.iter().flat_map(|c| &c.rsdas))
        {
            buf.name.clone_from(&r.item.name);
            buf.columns[0].push(r.angle);
            buf.columns[1].push(r.velocity);
            buf.columns[2].push(r.torque);
        }
        let mut node_angles = node_angles.into_iter();
        for (buf, (_, _, state)) in s.nodes.iter_mut().zip(&nodes) {
            match *state {
                NodeState::Xyz { pos, vel } => {
                    push3(&mut buf.pos, pos);
                    push3(&mut buf.vel, vel);
                }
                NodeState::XyzD { pos, vel, slope } => {
                    push3(&mut buf.pos, pos);
                    push3(&mut buf.vel, vel);
                    push3(&mut buf.slope, slope);
                }
                NodeState::XyzRot {
                    pos, vel, ang_vel, ..
                } => {
                    push3(&mut buf.pos, pos);
                    push3(&mut buf.vel, vel);
                    push3(&mut buf.rot, node_angles.next()?);
                    push3(&mut buf.ang_vel, ang_vel);
                }
                NodeState::Unsupported => {}
            }
        }
        self.series = Some(s);
        Some(())
    }

    /// Close the output and return its text. In series mode this appends the
    /// buffers (`ChOutputASCII::WriteBuffers`, called by the C++ destructor).
    pub fn finish(mut self) -> String {
        if self.mode == Mode::Series {
            let s = self.series.take().unwrap_or_default();
            write_buffers(&mut self.text, &s);
        }
        self.text
    }
}

fn data(out: &mut String, name: &str, values: &[f64]) {
    out.push_str(name);
    out.push(' ');
    for &v in values {
        out.push_str(&stream(v));
        out.push(' ');
    }
    out.push('\n');
}

fn write_buffers(out: &mut String, s: &Series) {
    let _ = writeln!(out, "Num time frames {}", s.time.len());
    let _ = writeln!(out, "Num bodies:     {}", s.bodies.len());
    let _ = writeln!(out, "Num shafts:     {}", s.shafts.len());
    let _ = writeln!(out, "Num joints:     {}", s.joints.len());
    let _ = writeln!(out, "Num TSDAs:      {}", s.tsdas.len());
    let _ = writeln!(out, "Num RSDAs:      {}", s.rsdas.len());
    let _ = writeln!(out, "Num FEA nodes:  {}", s.nodes.len());
    let _ = writeln!(out, "Num channels:   {}", s.channels.len());
    data(out, "Time", &s.time);
    let groups: [(&str, &[Named], &[&str]); 5] = [
        (
            "Body ",
            &s.bodies,
            &["  pos", "  rot", "  lin_vel", "  ang_vel"],
        ),
        ("Shaft ", &s.shafts, &["  pos", "  vel"]),
        (
            "Joint",
            &s.joints,
            &[" rforce1", " rtorque1", " rforce2", " rtorque2"],
        ),
        (
            "TSDA ",
            &s.tsdas,
            &[" point1", " point2", " len", " vel", " force"],
        ),
        ("RSDA ", &s.rsdas, &[" ang", " vel", " torque"]),
    ];
    for (head, buffers, labels) in groups {
        for buf in buffers {
            let _ = writeln!(out, "{head}{}", buf.name);
            for (label, column) in labels.iter().zip(&buf.columns) {
                data(out, label, column);
            }
        }
    }
    for n in &s.nodes {
        let _ = writeln!(out, "FEA node {} {}", n.mesh, n.id);
        data(out, "  pos", &n.pos);
        data(out, "  lin_vel", &n.vel);
        if n.has_rot {
            data(out, "  rot", &n.rot);
            data(out, "  ang_vel", &n.ang_vel);
        }
        if n.has_slope {
            data(out, "  slope", &n.slope);
        }
    }
    for (name, units, values) in &s.channels {
        let _ = writeln!(out, "Channel {name} [{units}]");
        data(out, "  values", values);
    }
}

/// Most lines of an output program.
pub const MAX_PROGRAM_LINES: usize = 1_000_000;
/// Most bytes of an output program. The text grows to about five times the program
/// (`write,0,0` gives a 47-byte frame head), and series buffers hold 8 bytes per number.
pub const MAX_PROGRAM_BYTES: usize = 4 << 20;
/// Most component lists (`assembly` lines) in one frame of an output program.
pub const MAX_ASSEMBLIES: usize = 65_536;

/// Run an output program and return the text of the closed writer. One item per line,
/// fields separated by commas (names cannot hold commas or line breaks):
/// `assembly` starts a component list of the current frame;
/// `body,id,name,` then 19 COM and 19 REF values (position, rotation WXYZ, velocity,
/// angular velocity, acceleration, angular acceleration);
/// `shaft,id,name,pos,vel,acc,load`; `joint,id,name,` force 1, torque 1, force 2,
/// torque 2, then any number of violations; `couple,id,name,shaft1,shaft2,pos,vel,acc,r1,r2`;
/// `bushing,id,name,` force, torque; `tsda,id,name,` point 1, point 2, length, velocity,
/// force; `rsda,id,name,angle,velocity,torque`; `lin_motor|rot_motor,id,name,pos,vel,force`;
/// `mesh,id,name`; `node,id,kind,values` with kind `unsupported`, `xyz` (6 values),
/// `xyzd` (9) or `xyzrot` (13, rotation WXYZ after the velocity);
/// `channel,name,units,value`; and `write,frame,time`, which writes the frame and starts
/// a new one. Returns `None` for a malformed line, a node before its mesh, a write that
/// [`AsciiOutput::write`] rejects, more than [`MAX_PROGRAM_BYTES`] bytes or
/// [`MAX_PROGRAM_LINES`] lines, or more than
/// [`MAX_ASSEMBLIES`] component lists in one frame.
pub fn output_from_program(program: &str, mode: Mode) -> Option<String> {
    if program.len() > MAX_PROGRAM_BYTES || program.lines().nth(MAX_PROGRAM_LINES).is_some() {
        return None;
    }
    fn numbers(fields: &[&str]) -> Option<Vec<f64>> {
        fields.iter().map(|s| s.parse().ok()).collect()
    }
    fn exact<const N: usize>(fields: &[&str]) -> Option<[f64; N]> {
        numbers(fields)?.try_into().ok()
    }
    fn v(a: &[f64]) -> Vec3 {
        Vec3::new(a[0], a[1], a[2])
    }
    fn q(a: &[f64]) -> Quat {
        Quat::new(a[0], a[1], a[2], a[3])
    }
    fn frame(a: &[f64]) -> FrameState {
        FrameState {
            pos: v(a),
            rot: q(&a[3..]),
            vel: v(&a[7..]),
            ang_vel: v(&a[10..]),
            acc: v(&a[13..]),
            ang_acc: v(&a[16..]),
        }
    }
    let mut out = AsciiOutput::new(mode);
    let mut groups: Vec<Components> = Vec::new();
    let mut channels = Vec::new();
    for line in program.lines() {
        let fields: Vec<&str> = line.split(',').collect();
        let (kind, rest) = fields.split_first()?;
        if *kind == "assembly" && rest.is_empty() {
            if groups.len() == MAX_ASSEMBLIES {
                return None;
            }
            groups.push(Components::default());
            continue;
        }
        if *kind == "channel" {
            let [name, units, value] = rest else {
                return None;
            };
            channels.push(Channel {
                name: (*name).into(),
                units: (*units).into(),
                value: value.parse().ok()?,
            });
            continue;
        }
        if *kind == "write" {
            let [frame, time] = rest else {
                return None;
            };
            let refs: Vec<&Components> = groups.iter().collect();
            out.write(frame.parse().ok()?, time.parse().ok()?, &refs, &channels)?;
            groups.clear();
            channels.clear();
            continue;
        }
        let [id, name, values @ ..] = rest else {
            return None;
        };
        let c = groups.last_mut()?;
        if *kind == "node" {
            let a = numbers(values)?;
            let state = match (*name, a.len()) {
                ("unsupported", 0) => NodeState::Unsupported,
                ("xyz", 6) => NodeState::Xyz {
                    pos: v(&a),
                    vel: v(&a[3..]),
                },
                ("xyzd", 9) => NodeState::XyzD {
                    pos: v(&a),
                    vel: v(&a[3..]),
                    slope: v(&a[6..]),
                },
                ("xyzrot", 13) => NodeState::XyzRot {
                    pos: v(&a),
                    vel: v(&a[3..]),
                    rot: q(&a[6..]),
                    ang_vel: v(&a[10..]),
                },
                _ => return None,
            };
            c.mesh_nodes
                .last_mut()?
                .nodes
                .push((id.parse().ok()?, state));
            continue;
        }
        let id: i32 = id.parse().ok()?;
        let item = Item {
            id,
            name: (*name).into(),
        };
        match *kind {
            "body" => {
                let a: [f64; 38] = exact(values)?;
                c.bodies.push(Body {
                    item,
                    com: frame(&a),
                    reference: frame(&a[19..]),
                });
            }
            "shaft" => {
                let [pos, vel, acc, load] = exact(values)?;
                c.shafts.push(Shaft {
                    item,
                    pos,
                    vel,
                    acc,
                    load,
                });
            }
            "joint" => {
                let a = numbers(values)?;
                if a.len() < 12 {
                    return None;
                }
                c.joints.push(Joint {
                    item,
                    force1: v(&a),
                    torque1: v(&a[3..]),
                    force2: v(&a[6..]),
                    torque2: v(&a[9..]),
                    violations: a[12..].to_vec(),
                });
            }
            "couple" => {
                let [shaft1, shaft2, values @ ..] = values else {
                    return None;
                };
                let [rel_pos, rel_vel, rel_acc, reaction1, reaction2] = exact(values)?;
                c.couples.push(Couple {
                    item,
                    shaft1: (*shaft1).into(),
                    shaft2: (*shaft2).into(),
                    rel_pos,
                    rel_vel,
                    rel_acc,
                    reaction1,
                    reaction2,
                });
            }
            "bushing" => {
                let a: [f64; 6] = exact(values)?;
                c.bushings.push(BodyBodyLoad {
                    item,
                    force: v(&a),
                    torque: v(&a[3..]),
                });
            }
            "tsda" => {
                let a: [f64; 9] = exact(values)?;
                c.tsdas.push(Tsda {
                    item,
                    point1: v(&a),
                    point2: v(&a[3..]),
                    length: a[6],
                    velocity: a[7],
                    force: a[8],
                });
            }
            "rsda" => {
                let [angle, velocity, torque] = exact(values)?;
                c.rsdas.push(Rsda {
                    item,
                    angle,
                    velocity,
                    torque,
                });
            }
            "lin_motor" | "rot_motor" => {
                let [pos, vel, force] = exact(values)?;
                let motor = Motor {
                    item,
                    pos,
                    vel,
                    force,
                };
                if *kind == "lin_motor" {
                    c.lin_motors.push(motor);
                } else {
                    c.rot_motors.push(motor);
                }
            }
            "mesh" if values.is_empty() => c.mesh_nodes.push(MeshNodes {
                mesh_name: item.name,
                mesh_id: id,
                nodes: Vec::new(),
            }),
            _ => return None,
        }
    }
    Some(out.finish())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn oversized_programs_are_rejected_not_cut() {
        // Lines past the limit were dropped and the rest written.
        let long = "assembly\nwrite,0,0\n".repeat(MAX_PROGRAM_LINES / 2 + 1);
        assert!(output_from_program(&long, Mode::Frames).is_none());
        // One component list per `assembly` line: about 240 bytes from 9 bytes of text.
        let lists = "assembly\n".repeat(MAX_ASSEMBLIES + 1);
        assert!(output_from_program(&lists, Mode::Frames).is_none());
        let at_limit = "assembly\n".repeat(MAX_ASSEMBLIES) + "write,0,0\n";
        assert!(output_from_program(&at_limit, Mode::Frames).is_some());
        // One million frame heads grew the text to 46 MB from 10 MB.
        let heads = "write,0,0\n".repeat(MAX_PROGRAM_BYTES / 10 + 1);
        assert!(output_from_program(&heads, Mode::Frames).is_none());
    }

    #[test]
    fn malformed_programs_are_rejected() {
        let ok = "assembly\nshaft,1,s,0,0,0,0\nwrite,0,0\n";
        assert!(output_from_program(ok, Mode::Frames).is_some());
        for bad in [
            "shaft,1,s,0,0,0,0\n",
            "assembly\nshaft,1,s,0,0,0\n",
            "assembly\nshaft,x,s,0,0,0,0\n",
            "assembly\nnode,1,xyz,0,0,0,0,0,0\n",
            "assembly\nmesh,1,m\nnode,1,xyz,0,0,0\n",
            "assembly\njoint,1,j,0,0,0\n",
            "assembly\nbogus,1,b\n",
            "channel,a,b\n",
            "write,0\n",
        ] {
            assert!(output_from_program(bad, Mode::Frames).is_none(), "{bad}");
        }
    }

    fn body(name: &str, x: f64) -> Body {
        let frame = FrameState {
            pos: Vec3::new(x, 0., 0.),
            ..FrameState::default()
        };
        Body {
            item: Item {
                id: 3,
                name: name.into(),
            },
            com: frame,
            reference: frame,
        }
    }

    #[test]
    fn series_rejects_changed_counts_and_bad_rotations_without_change() {
        let mut out = AsciiOutput::new(Mode::Series);
        let one = Components {
            bodies: vec![body("a", 1.)],
            ..Components::default()
        };
        let two = Components {
            bodies: vec![body("a", 1.), body("b", 2.)],
            ..Components::default()
        };
        let channel = Channel {
            name: "c".into(),
            units: "m".into(),
            value: 1.,
        };
        assert!(out.write(0, 0., &[&one], &[]).is_some());
        assert!(out.write(1, 0.1, &[&two], &[]).is_none());
        assert!(out.write(1, 0.1, &[&one], &[channel]).is_none());
        let mut bad = one.clone();
        bad.bodies[0].reference.rot = Quat::new(2., 0., 0., 0.);
        assert!(out.write(1, 0.1, &[&bad], &[]).is_none());
        assert_eq!(out.samples(), 1);
        // A first write with a bad rotation leaves no buffers.
        let mut fresh = AsciiOutput::new(Mode::Series);
        assert!(fresh.write(0, 0., &[&bad], &[]).is_none());
        assert_eq!(fresh.samples(), 0);
        assert!(fresh.write(0, 0., &[&two], &[]).is_some());
        assert!(fresh.finish().contains("Num bodies:     2\n"));
    }

    #[test]
    fn names_follow_the_cxx_helpers() {
        assert_eq!(file_name("out", "run", Mode::Series), "out/run.SERIES.txt");
        assert_eq!(format_name(0), Some("ASCII"));
        assert_eq!(format_name(1), Some("HDF5"));
        assert_eq!(format_name(2), Some("NONE"));
        assert_eq!(format_name(3), None);
        let mesh = MeshNodes {
            mesh_id: 7,
            ..MeshNodes::default()
        };
        assert_eq!(mesh.output_name(), "mesh_7");
        assert_eq!(AsciiOutput::new(Mode::Frames).finish(), "");
        assert_eq!(
            AsciiOutput::new(Mode::Series).finish(),
            "Num time frames 0\nNum bodies:     0\nNum shafts:     0\nNum joints:     0\nNum TSDAs:      0\nNum RSDAs:      0\nNum FEA nodes:  0\nNum channels:   0\nTime \n"
        );
    }
}
