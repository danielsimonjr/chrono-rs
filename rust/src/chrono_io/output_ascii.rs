// Copyright (c) 2025 projectchrono.org. BSD license, see LICENSE.
//! `ChOutputASCII`: the text database of `ChOutput`. Numbers print as
//! `ostream << double` with the default precision of 6, vectors as `x  y  z` and
//! quaternions as `e0  e1  e2  e3`, as `ChVector3` and `ChQuaternion` print them.
//! The text matches the C++ file byte for byte, including the missing space after
//! `Joint` in `SERIES` mode (ChOutputASCII.cpp, `m_stream << "Joint" << buf.name`).
use super::output::{check_size, Channel, Components, OutputError, OutputMode, Series};
use crate::cxx_text::stream;
use crate::math::{Quat, Vec3};
use std::fmt::Write;

/// Largest `FRAMES` text the database holds, in bytes. A write that would pass it is
/// refused with [OutputError::Size]. The `SERIES` text is bounded by
/// [super::output::MAX_SERIES_VALUES] numbers of at most 14 bytes each.
pub const MAX_BYTES: usize = 16 * 1024 * 1024;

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

/// An ASCII output database. [OutputAscii::finish] returns the file text.
#[derive(Clone, Debug, PartialEq)]
pub struct OutputAscii {
    mode: OutputMode,
    text: String,
    series: Series,
}

impl OutputAscii {
    pub fn new(mode: OutputMode) -> Self {
        Self {
            mode,
            text: String::new(),
            series: Series::default(),
        }
    }

    pub fn mode(&self) -> OutputMode {
        self.mode
    }

    /// `ChOutput::Write` for several component sets and channels.
    pub fn write(
        &mut self,
        frame: i32,
        time: f64,
        sets: &[&Components],
        channels: &[Channel],
    ) -> Result<(), OutputError> {
        check_size(sets, channels)?;
        if self.mode == OutputMode::Series {
            return self.series.record(time, sets, channels);
        }
        let _ = frame;
        let text = frame_text(time, sets, channels);
        if self.text.len() + text.len() > MAX_BYTES {
            return Err(OutputError::Size);
        }
        self.text.push_str(&text);
        Ok(())
    }

    /// The file text; in `SERIES` mode the buffers are written here, as in the C++
    /// destructor.
    pub fn finish(&self) -> String {
        let mut text = self.text.clone();
        if self.mode == OutputMode::Series {
            series_text(&mut text, &self.series);
        }
        text
    }
}

fn frame_text(time: f64, sets: &[&Components], channels: &[Channel]) -> String {
    let mut s = String::new();
    let _ = write!(
        s,
        "=====================================\nTime: {}\n",
        stream(time)
    );
    for b in sets.iter().flat_map(|c| &c.bodies) {
        let (c, r) = (&b.com, &b.reference);
        let _ = writeln!(s, "Body {} '{}'", b.id, b.name);
        let _ = writeln!(s, "  COM frame: {}  |  {}", v3(c.pos), q4(c.rot));
        let _ = writeln!(s, "  COM vel:   {}  |  {}", v3(c.lin_vel), v3(c.ang_vel));
        let _ = writeln!(s, "  COM acc:   {}  |  {}", v3(c.lin_acc), v3(c.ang_acc));
        let _ = writeln!(s, "  REF frame: {}  |  {}", v3(r.pos), q4(r.rot));
        let _ = writeln!(s, "  REF vel:   {}  |  {}", v3(r.lin_vel), v3(r.ang_vel));
        let _ = writeln!(s, "  REF acc:   {}  |  {}", v3(r.lin_acc), v3(r.ang_acc));
    }
    for x in sets.iter().flat_map(|c| &c.markers) {
        let _ = writeln!(s, "Marker {} '{}'", x.id, x.name);
        let _ = writeln!(s, "  POS: {}", v3(x.pos));
        let _ = writeln!(s, "  VEL: {}", v3(x.vel));
        let _ = writeln!(s, "  ACC: {}", v3(x.acc));
    }
    for x in sets.iter().flat_map(|c| &c.shafts) {
        let _ = writeln!(s, "Shaft {} '{}'", x.id, x.name);
        let _ = writeln!(
            s,
            "  POS/VEL/ACC: {} {} {}",
            stream(x.pos),
            stream(x.vel),
            stream(x.acc)
        );
        let _ = writeln!(s, "  LOAD:        {}", stream(x.load));
    }
    for j in sets.iter().flat_map(|c| &c.joints) {
        let _ = writeln!(s, "Joint {} '{}'", j.id, j.name);
        let _ = writeln!(
            s,
            "  REACTION FORCE 1/2:  {}  |  {}",
            v3(j.force1),
            v3(j.force2)
        );
        let _ = writeln!(
            s,
            "  REACTION TORQUE 1/2: {}  |  {}",
            v3(j.torque1),
            v3(j.torque2)
        );
        s.push_str("  VIOLATIONS:      ");
        for v in &j.violations {
            let _ = write!(s, "{} ", stream(*v));
        }
        s.push('\n');
    }
    for x in sets.iter().flat_map(|c| &c.couples) {
        let _ = writeln!(s, "Couple {} '{}'", x.id, x.name);
        let _ = writeln!(s, "  SHAFTS 1/2:      {} {}", x.shaft1, x.shaft2);
        let _ = writeln!(
            s,
            "  REL POS/VEL/ACC: {} {} {}",
            stream(x.pos),
            stream(x.vel),
            stream(x.acc)
        );
        let _ = writeln!(
            s,
            "  REACTION 1/2:    {} {}",
            stream(x.reaction1),
            stream(x.reaction2)
        );
    }
    for x in sets.iter().flat_map(|c| &c.bushings) {
        let _ = writeln!(s, "Body-body load {} '{}'", x.id, x.name);
        let _ = writeln!(s, "  FORCE:  {}", v3(x.force));
        let _ = writeln!(s, "  TORQUE: {}", v3(x.torque));
    }
    for x in sets.iter().flat_map(|c| &c.tsdas) {
        let _ = writeln!(s, "TSDA {} '{}'", x.id, x.name);
        let _ = writeln!(s, "  POINTS 1/2: {}  |  {}", v3(x.point1), v3(x.point2));
        let _ = writeln!(
            s,
            "  LEN/VEL:    {} {}",
            stream(x.length),
            stream(x.velocity)
        );
        let _ = writeln!(s, "  FORCE:      {}", stream(x.force));
    }
    for x in sets.iter().flat_map(|c| &c.rsdas) {
        let _ = writeln!(s, "RSDA {} '{}'", x.id, x.name);
        let _ = writeln!(s, "  ANG/VEL: {} {}", stream(x.angle), stream(x.velocity));
        let _ = writeln!(s, "  TORQUE:  {}", stream(x.torque));
    }
    for x in sets.iter().flat_map(|c| &c.lin_motors) {
        let _ = writeln!(s, "Lin motor {} '{}'", x.id, x.name);
        let _ = writeln!(s, "  POS/VEL: {} {}", stream(x.pos), stream(x.vel));
        let _ = writeln!(s, "  FORCE:   {}", stream(x.load));
    }
    for x in sets.iter().flat_map(|c| &c.rot_motors) {
        let _ = writeln!(s, "Rot motor {} '{}'", x.id, x.name);
        let _ = writeln!(s, "  ANG/VEL: {} {}", stream(x.pos), stream(x.vel));
        let _ = writeln!(s, "  TORQUE:  {}", stream(x.load));
    }
    for m in sets.iter().flat_map(|c| &c.mesh_nodes) {
        for n in &m.nodes {
            let _ = writeln!(s, "FEA node {} '{}'", n.id, m.mesh);
            let _ = writeln!(s, "  POS/VEL:     {}  |  {}", v3(n.pos), v3(n.lin_vel));
            if let Some((q, w)) = n.rot {
                let _ = writeln!(s, "  ROT/ANG VEL: {}  |  {}", q4(q), v3(w));
            }
            if let Some(d) = n.slope {
                let _ = writeln!(s, "  SLOPE:       {}", v3(d));
            }
        }
    }
    for c in channels {
        let _ = writeln!(s, "Channel {} [{}]: {}", c.name, c.units, stream(c.value));
    }
    s
}

fn data(s: &mut String, name: &str, values: &[f64]) {
    s.push_str(name);
    s.push(' ');
    for v in values {
        let _ = write!(s, "{} ", stream(*v));
    }
    s.push('\n');
}

fn series_text(s: &mut String, b: &Series) {
    let _ = writeln!(s, "Num time frames {}", b.time.len());
    let _ = writeln!(s, "Num bodies:     {}", b.bodies.len());
    let _ = writeln!(s, "Num shafts:     {}", b.shafts.len());
    let _ = writeln!(s, "Num joints:     {}", b.joints.len());
    let _ = writeln!(s, "Num TSDAs:      {}", b.tsdas.len());
    let _ = writeln!(s, "Num RSDAs:      {}", b.rsdas.len());
    let _ = writeln!(s, "Num FEA nodes:  {}", b.nodes.len());
    let _ = writeln!(s, "Num channels:   {}", b.channels.len());
    s.push_str("Time ");
    for t in &b.time {
        let _ = write!(s, "{} ", stream(*t));
    }
    s.push('\n');
    for x in &b.bodies {
        let _ = writeln!(s, "Body {}", x.name);
        data(s, "  pos", &x.pos);
        data(s, "  rot", &x.rot);
        data(s, "  lin_vel", &x.lin_vel);
        data(s, "  ang_vel", &x.ang_vel);
    }
    for x in &b.shafts {
        let _ = writeln!(s, "Shaft {}", x.name);
        data(s, "  pos", &x.pos);
        data(s, "  vel", &x.vel);
    }
    for x in &b.joints {
        let _ = writeln!(s, "Joint{}", x.name);
        data(s, " rforce1", &x.force1);
        data(s, " rtorque1", &x.torque1);
        data(s, " rforce2", &x.force2);
        data(s, " rtorque2", &x.torque2);
    }
    for x in &b.tsdas {
        let _ = writeln!(s, "TSDA {}", x.name);
        data(s, " point1", &x.point1);
        data(s, " point2", &x.point2);
        data(s, " len", &x.len);
        data(s, " vel", &x.vel);
        data(s, " force", &x.force);
    }
    for x in &b.rsdas {
        let _ = writeln!(s, "RSDA {}", x.name);
        data(s, " ang", &x.ang);
        data(s, " vel", &x.vel);
        data(s, " torque", &x.torque);
    }
    for x in &b.nodes {
        let _ = writeln!(s, "FEA node {} {}", x.mesh, x.id);
        data(s, "  pos", &x.pos);
        data(s, "  lin_vel", &x.lin_vel);
        if x.has_rot {
            data(s, "  rot", &x.rot);
            data(s, "  ang_vel", &x.ang_vel);
        }
        if x.has_slope {
            data(s, "  slope", &x.slope);
        }
    }
    for x in &b.channels {
        let _ = writeln!(s, "Channel {} [{}]", x.name, x.units);
        data(s, "  values", &x.values);
    }
}
