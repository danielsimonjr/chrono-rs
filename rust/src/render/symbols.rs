// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Symbols of the visual systems: frames, contacts, link loads, labels, color bars and image files.
use super::{
    scene::{Material, Object, Particle, Scene},
    shapes::{self, Segments},
};
use crate::{
    basis::Basis3,
    color::Color,
    cxx_text::{general, scientific_point},
    math::{Frame, Quat, Vec3},
};

/// `PointPointFrame` of `ChVisualSystemVSG`: the middle of two points with Y along the segment,
/// and its length. A unit segment, spring or cylinder with this pose connects the points.
pub fn between(a: Vec3, b: Vec3) -> (Frame, f64) {
    let d = b - a;
    let axes = Basis3::from_axis_x(d, None).map(Basis3::axes);
    let [x, y, z] = axes.unwrap_or([Vec3::X, Vec3::Y, Vec3::Z]);
    (
        Frame::new(0.5 * (a + b), Quat::from_axes(z, x, y)),
        d.norm(),
    )
}

/// A unit segment, spring or cylinder along Y, moved between two points.
pub fn stretched(a: Vec3, b: Vec3, radius: f64, color: Color) -> Particle {
    let (frame, length) = between(a, b);
    Particle {
        frame,
        color,
        scale: Vec3::new(radius, length, radius),
        visible: length > 0.,
    }
}

/// Frames that the visual systems show.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FrameKind {
    World,
    Body,
    Com,
    Link1,
    Link2,
}

impl FrameKind {
    pub const ALL: [Self; 5] = [Self::World, Self::Body, Self::Com, Self::Link1, Self::Link2];

    /// Brightness of the red, green and blue axes in `createFrameSymbol`.
    pub fn brightness(self) -> f32 {
        match self {
            Self::Link1 => 0.75,
            Self::Link2 => 0.5,
            _ => 1.,
        }
    }

    /// The frames inside of bodies show through them.
    pub fn overlay(self) -> bool {
        matches!(self, Self::Com | Self::Link1 | Self::Link2)
    }

    fn width(self) -> f32 {
        match self {
            Self::Link1 | Self::Link2 => 1.,
            _ => 2.,
        }
    }
}

/// Reference and center of mass frames of a body.
#[derive(Clone, Copy, Debug)]
pub struct BodyState {
    pub frame: Frame,
    pub com: Frame,
    /// Fixed bodies have no symbols.
    pub fixed: bool,
}

/// The two frames of a link and the reaction in the second one.
#[derive(Clone, Copy, Debug)]
pub struct LinkState {
    pub frames: [Frame; 2],
    pub force: Vec3,
    pub torque: Vec3,
}

/// A contact as in `ReportContactCallback`. The X axis of PLANE is the normal from A to B. The
/// loads are in this plane.
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    pub points: [Vec3; 2],
    pub plane: Quat,
    pub distance: f64,
    pub force: Vec3,
    pub torque: Vec3,
}

/// Contact vectors of `ContactsDrawMode`. `ChVisualSystemVSG` has the first and the last one, with
/// a force scale of 1 m for each kN.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ContactDraw {
    Normal,
    Distance,
    NormalForce,
    Force,
}

impl ContactDraw {
    pub const ALL: [Self; 4] = [Self::Normal, Self::Distance, Self::NormalForce, Self::Force];

    /// End points and color.
    pub fn vector(self, c: &Contact, scale: f64) -> (Vec3, Vec3, Color) {
        let [a, b] = c.points;
        let normal = c.plane.rotate(Vec3::X);
        match self {
            Self::Normal => (b, b - scale * normal, Color::new(0.16, 0.96, 0.23)),
            Self::Distance if c.distance > 0. => (a, b, Color::new(20. / 255., 1., 0.)),
            Self::Distance => (a, b, Color::new(1., 60. / 255., 60. / 255.)),
            Self::NormalForce => (a, a + scale * c.force.x * normal, Color::new(1., 0., 0.)),
            Self::Force => {
                let end = a + c.plane.rotate(scale * c.force);
                (a, end, Color::new(0.94, 0.96, 0.16))
            }
        }
    }
}

/// Values of `ContactsLabelMode`, in its order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ContactLabel {
    Distance,
    Force,
    NormalForce,
    TangentForce,
    Torque,
    SpinTorque,
    RollTorque,
}

impl ContactLabel {
    pub const ALL: [Self; 7] = [
        Self::Distance,
        Self::Force,
        Self::NormalForce,
        Self::TangentForce,
        Self::Torque,
        Self::SpinTorque,
        Self::RollTorque,
    ];

    pub fn value(self, c: &Contact) -> f64 {
        match self {
            Self::Distance => c.distance,
            Self::Force => c.force.norm(),
            Self::NormalForce => c.force.x,
            Self::TangentForce => c.force.y.hypot(c.force.z),
            Self::Torque => c.torque.norm(),
            Self::SpinTorque => c.torque.x,
            Self::RollTorque => c.torque.y.hypot(c.torque.z),
        }
    }
}

/// Values of `LinkLabelMode`: norm, X, Y and Z of the force, then of the torque.
pub fn link_value(link: &LinkState, mode: usize) -> Option<f64> {
    let v = if mode < 4 { link.force } else { link.torque };
    [v.norm(), v.x, v.y, v.z]
        .get(mode % 4)
        .copied()
        .filter(|_| mode < 8)
}

/// A number as `printf("% 6.3g")` writes it.
pub fn label(value: f64) -> String {
    let text = general(value, 3);
    let sign = if text.starts_with('-') { "" } else { " " };
    format!("{:>6}", format!("{sign}{text}"))
}

/// Five texts below a color bar of `ChGuiComponentVSG`, with equal distances. A bimodal bar has
/// zero in the middle.
pub fn legend(range: [f64; 2], bimodal: bool) -> Option<[String; 5]> {
    let [low, high] = range.map(|v| v as f32);
    if !(low.is_finite() && high.is_finite() && low < high) || (bimodal && !(low < 0. && high > 0.))
    {
        return None;
    }
    let value = |i: usize| {
        let i = i as f32;
        f64::from(match (bimodal, i <= 2.) {
            (false, _) => low + i * ((high - low) / 4.),
            (true, true) => low + i * ((0. - low) / 2.),
            (true, false) => (i - 2.) * (high / 2.),
        })
    };
    let text = |v: f64| {
        if v == 0. || (0.01..100.).contains(&v.abs()) {
            format!("{v:.2}")
        } else {
            format!("{:>6}", scientific_point(v, 1))
        }
    };
    Some(std::array::from_fn(|i| text(value(i))))
}

/// Switches and sizes of the symbols. A size of zero hides a symbol.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Options {
    /// Axis length of each [FrameKind] in m.
    pub frames: [f64; 5],
    /// Height of the center of mass symbol in m.
    pub com: f64,
    pub contacts: Option<ContactDraw>,
    /// Length of a normal, or m for each N.
    pub contact_scale: f64,
    /// Show the link torque instead of the force.
    pub link_torque: bool,
    /// m for each N or N m.
    pub link_scale: f64,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            frames: [0.; 5],
            com: 0.,
            contacts: None,
            contact_scale: 1.,
            link_torque: false,
            link_scale: 0.,
        }
    }
}

/// The objects of a scene that show the symbols of a system.
#[derive(Clone, Copy, Debug)]
pub struct Symbols {
    frames: [usize; 5],
    com: usize,
    contacts: usize,
    links: usize,
}

impl Symbols {
    pub fn new(scene: &mut Scene) -> Option<Self> {
        let line = |width| Material {
            line_width: width,
            ..Material::unlit(Color::WHITE)
        };
        let materials = [scene.add_material(line(1.))?, scene.add_material(line(2.))?];
        let mut frames = [0; 5];
        for kind in FrameKind::ALL {
            let v = kind.brightness();
            let colors = [
                Color::new(v, 0., 0.),
                Color::new(0., v, 0.),
                Color::new(0., 0., v),
            ];
            let mesh = scene.add_lines(&shapes::unit_axes(), &colors.map(|c| [c; 2]))?;
            let material = materials[usize::from(kind.width() > 1.)];
            frames[kind as usize] = scene.add_object(Object {
                overlay: kind.overlay(),
                casts_shadow: false,
                ..Object::new(mesh, material)
            })?;
        }
        let segment = scene.add_lines(&shapes::unit_segment(), &[])?;
        let mut vectors = || {
            scene.add_object(Object {
                overlay: true,
                casts_shadow: false,
                ..Object::new(segment, materials[0])
            })
        };
        let (contacts, links) = (vectors()?, vectors()?);
        // Three circles around the center of mass, visible through the body.
        let com = scene.add_lines(&com_symbol(), &[])?;
        let com = scene.add_object(Object {
            overlay: true,
            casts_shadow: false,
            tint: Color::new(0.95, 0.85, 0.1),
            ..Object::new(com, materials[0])
        })?;
        let symbols = Self {
            frames,
            com,
            contacts,
            links,
        };
        symbols
            .update(scene, &Options::default(), &[], &[], &[])
            .then_some(symbols)
    }

    /// Show the state of a system.
    pub fn update(
        &self,
        scene: &mut Scene,
        options: &Options,
        bodies: &[BodyState],
        links: &[LinkState],
        contacts: &[Contact],
    ) -> bool {
        let symbol = |frame: Frame, size: f64| Particle {
            frame,
            color: Color::WHITE,
            scale: Vec3::new(size, size, size),
            visible: size > 0.,
        };
        let moving = || bodies.iter().filter(|b| !b.fixed);
        let frames = FrameKind::ALL.iter().all(|&kind| {
            let size = options.frames[kind as usize];
            let particles = match kind {
                _ if size == 0. => vec![],
                FrameKind::World => vec![symbol(Frame::IDENTITY, size)],
                FrameKind::Body => moving().map(|b| symbol(b.frame, size)).collect(),
                FrameKind::Com => moving().map(|b| symbol(b.com, size)).collect(),
                FrameKind::Link1 => links.iter().map(|l| symbol(l.frames[0], size)).collect(),
                FrameKind::Link2 => links.iter().map(|l| symbol(l.frames[1], size)).collect(),
            };
            scene.set_particles(self.frames[kind as usize], particles)
        });
        let com = moving().map(|b| Particle {
            color: Color::new(0.95, 0.85, 0.1),
            ..symbol(b.com, 0.5 * options.com)
        });
        let vectors = contacts.iter().filter_map(|c| {
            let (a, b, color) = options.contacts?.vector(c, options.contact_scale);
            Some(stretched(a, b, 1., color))
        });
        let loads = links.iter().map(|l| {
            let load = if options.link_torque {
                l.torque
            } else {
                l.force
            };
            let start = l.frames[1].position;
            let end = l.frames[1].transform_point(options.link_scale * load);
            stretched(start, end, 1., Color::new(250. / 255., 250. / 255., 0.))
        });
        frames
            && scene.set_particles(self.com, com.collect())
            && scene.set_particles(self.contacts, vectors.collect())
            && scene.set_particles(self.links, loads.collect())
    }
}

fn com_symbol() -> Segments {
    let circle = |axes: [Vec3; 2]| {
        let point = move |i: u32| {
            let (s, c) = (std::f64::consts::TAU * f64::from(i % 24) / 24.).sin_cos();
            c * axes[0] + s * axes[1]
        };
        (0..24).map(move |i| [point(i), point(i + 1)])
    };
    [[Vec3::X, Vec3::Y], [Vec3::Y, Vec3::Z], [Vec3::Z, Vec3::X]]
        .into_iter()
        .flat_map(circle)
        .collect()
}

/// Segments of `tools::DrawArrow`. The head lies in the plane with the given normal.
pub fn arrow(start: Vec3, end: Vec3, normal: Vec3, sharp: bool) -> Segments {
    let d = (end - start).normalized();
    let hint = Some(normal).filter(|n| n.norm() > 0.);
    let axes = Basis3::from_axis_x(end - start, hint).map(Basis3::axes);
    let w = axes.map_or(Vec3::Z, |axes| axes[2]);
    let head = |side: Vec3| {
        if sharp {
            end + 0.1 * side - 0.5 * d
        } else {
            end + 0.25 * (side - d)
        }
    };
    vec![[start, end], [end, head(w)], [end, head(-w)]]
}

/// The 12 edges of a box, as `tools::DrawAllBoundingBoxes` shows them.
pub fn box_edges(low: Vec3, high: Vec3) -> Segments {
    let corner = |i: usize| {
        let pick = |bit: usize, a: f64, b: f64| if i & bit == 0 { a } else { b };
        Vec3::new(
            pick(1, low.x, high.x),
            pick(2, low.y, high.y),
            pick(4, low.z, high.z),
        )
    };
    (0..8)
        .flat_map(|i| {
            let bits = [1, 2, 4].into_iter().filter(move |b| i & b == 0);
            bits.map(move |b| [corner(i), corner(i | b)])
        })
        .collect()
}

/// Name of a saved video frame.
pub fn image_name(index: usize) -> String {
    format!("img_{index:05}.png")
}

/// A PNG file from RGBA8 pixels, the top row first. The data are stored without compression.
pub fn png(width: u32, height: u32, rgba: &[u8]) -> Option<Vec<u8>> {
    let row = 4 * width as usize;
    if row == 0 || height == 0 || rgba.len() != row.checked_mul(height as usize)? {
        return None;
    }
    let mut raw = Vec::with_capacity(rgba.len() + height as usize);
    for line in rgba.chunks_exact(row) {
        raw.push(0);
        raw.extend_from_slice(line);
    }
    // A zlib stream of stored blocks.
    let mut data = vec![0x78, 0x01];
    let mut blocks = raw.chunks(65_535).peekable();
    while let Some(block) = blocks.next() {
        let n = block.len() as u16;
        data.push(u8::from(blocks.peek().is_none()));
        data.extend(n.to_le_bytes());
        data.extend((!n).to_le_bytes());
        data.extend_from_slice(block);
    }
    let (mut a, mut b) = (1u32, 0u32);
    for &byte in &raw {
        a = (a + u32::from(byte)) % 65_521;
        b = (b + a) % 65_521;
    }
    data.extend((b << 16 | a).to_be_bytes());

    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut chunk = |kind: &[u8; 4], body: &[u8]| {
        out.extend((body.len() as u32).to_be_bytes());
        let start = out.len();
        out.extend_from_slice(kind);
        out.extend_from_slice(body);
        let crc = out[start..].iter().fold(u32::MAX, |crc, &byte| {
            (0..8).fold(crc ^ u32::from(byte), |c, _| {
                c >> 1 ^ if c & 1 == 1 { 0xedb8_8320 } else { 0 }
            })
        });
        out.extend((!crc).to_be_bytes());
    };
    let mut header = [width.to_be_bytes(), height.to_be_bytes()].concat();
    header.extend([8, 6, 0, 0, 0]);
    chunk(b"IHDR", &header);
    chunk(b"IDAT", &data);
    chunk(b"IEND", &[]);
    Some(out)
}
