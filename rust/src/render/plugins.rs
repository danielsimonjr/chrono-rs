// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The views of `chrono_vsg/plugins`: force networks, vibration modes and flexible bodies.
use super::{
    fea::{circular_section, SectionLine, Surface},
    scene::{Material, Object, Particle, Scene},
    shapes,
};
use crate::cxx_text::general;
use crate::{
    color::{Color, Colormap},
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::TAU;

/// Color of a value between 0 and 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Colors {
    Map(Colormap),
    Ramp(Color, Color),
}

impl Colors {
    fn at(self, t: f32) -> Color {
        match self {
            Self::Map(map) => map.sample(f64::from(t)),
            Self::Ramp(low, high) => low.interp(high, t),
        }
    }
}

/// Settings of a [ForceNetwork]. The defaults are those of the C++.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetworkSettings {
    /// Lines instead of cylinders.
    pub lines: bool,
    pub colors: Colors,
    /// Values that get the first and the last color.
    pub range: [f64; 2],
    /// Cylinder radius at both ends of the range.
    pub radius: [f64; 2],
}

impl Default for NetworkSettings {
    fn default() -> Self {
        Self {
            lines: false,
            colors: Colors::Map(Colormap::Jet),
            range: [0., 1.],
            radius: [1e-3; 2],
        }
    }
}

impl NetworkSettings {
    /// The instance of a unit cylinder or of a unit segment for each element.
    pub fn particles(self, bonds: &[Bond]) -> impl Iterator<Item = Particle> + '_ {
        let [low, high] = self.range;
        let scale = if high > low {
            (1. / (high - low)) as f32
        } else {
            0.
        };
        bonds.iter().map(move |b| {
            let t = ((b.value - low as f32) * scale).clamp(0., 1.);
            let wide = (self.radius[1] - self.radius[0]) as f32;
            let radius = b.radius.unwrap_or(self.radius[0] as f32 + t * wide);
            let radius = if self.lines { 1. } else { radius };
            let color = b.color.unwrap_or_else(|| self.colors.at(t));
            cylinder(b.points, radius, color)
        })
    }
}

/// One element of a network. The value selects the color and the radius that are not given.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bond {
    pub points: [[f32; 3]; 2],
    pub value: f32,
    pub color: Option<Color>,
    pub radius: Option<f32>,
}

/// `ChForceNetworkVSG`: many segments in one draw call. The number of segments has a limit.
#[derive(Clone, Debug)]
pub struct ForceNetwork {
    pub settings: NetworkSettings,
    capacity: usize,
    lines: usize,
    cylinders: usize,
    shown: usize,
    dropped: usize,
    total_dropped: u64,
}

impl ForceNetwork {
    /// Add the objects of the network to a scene. DIVISIONS is the number of cylinder sides.
    pub fn new(scene: &mut Scene, capacity: usize, divisions: usize) -> Option<Self> {
        let solid = scene.add_material(Material::default())?;
        let line = scene.add_material(Material::unlit(Color::WHITE))?;
        let cylinder = scene.add_geometry(&shapes::unit_cylinder(divisions.clamp(3, 1000)), &[])?;
        // Along Z, as the cylinder.
        let segment = scene.add_lines(&vec![[-0.5 * Vec3::Z, 0.5 * Vec3::Z]], &[])?;
        let cylinders = scene.add_object(Object::new(cylinder, solid))?;
        let lines = scene.add_object(Object {
            casts_shadow: false,
            ..Object::new(segment, line)
        })?;
        let empty = scene.set_particles(cylinders, vec![]) && scene.set_particles(lines, vec![]);
        empty.then_some(Self {
            settings: NetworkSettings::default(),
            capacity,
            lines,
            cylinders,
            shown: 0,
            dropped: 0,
            total_dropped: 0,
        })
    }

    /// Replace all segments. Segments over the capacity are not drawn.
    pub fn set(&mut self, scene: &mut Scene, bonds: &[Bond]) -> bool {
        let s = self.settings;
        let shown = bonds.len().min(self.capacity);
        let particles = s.particles(&bonds[..shown]);
        let (target, other) = if s.lines {
            (self.lines, self.cylinders)
        } else {
            (self.cylinders, self.lines)
        };
        let done =
            scene.set_particles(target, particles.collect()) && scene.set_particles(other, vec![]);
        if done {
            self.shown = shown;
            self.dropped = bonds.len() - shown;
            self.total_dropped += self.dropped as u64;
        }
        done
    }

    pub fn set_visible(&self, scene: &mut Scene, visible: bool) -> bool {
        scene.set_visible(self.lines, visible) && scene.set_visible(self.cylinders, visible)
    }

    /// Segments in the image, segments over the capacity in the last call and in all calls.
    pub fn counts(&self) -> (usize, usize, u64) {
        (self.shown, self.dropped, self.total_dropped)
    }
}

/// A unit cylinder along Z between two points. The axis turns to positive Z, so that the rotation
/// always exists.
fn cylinder([a, b]: [[f32; 3]; 2], radius: f32, color: Color) -> Particle {
    let d: [f32; 3] = std::array::from_fn(|i| b[i] - a[i]);
    let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    let rotation = if length > 0. {
        let sign = if d[2] / length < 0. { -1. } else { 1. };
        let u = d.map(|x| x / length * sign);
        let w = 1. + u[2];
        let norm = (2. * w).sqrt();
        Quat::new(
            f64::from(w / norm),
            f64::from(-u[1] / norm),
            f64::from(u[0] / norm),
            0.,
        )
    } else {
        Quat::IDENTITY
    };
    let middle = |i: usize| f64::from((a[i] + b[i]) * 0.5);
    Particle {
        frame: Frame::new(Vec3::new(middle(0), middle(1), middle(2)), rotation),
        color,
        scale: Vec3::new(f64::from(radius), f64::from(radius), f64::from(length)),
        visible: true,
    }
}

/// A vibration mode with the velocity-level coordinates of its shape.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Shape {
    pub real: Vec<f64>,
    /// Empty for a real mode.
    pub imaginary: Vec<f64>,
    /// In Hz.
    pub frequency: f64,
    /// The damping ratio, for the text of the panel.
    pub damping: Option<f64>,
}

/// `ChModalVisualizationVSG` and `ChModalVisualSystemIrrlicht`: motion of a system in one of its vibration modes.
#[derive(Clone, Debug)]
pub struct ModalView {
    modes: Vec<Shape>,
    mode: usize,
    amplitude: f64,
    speed: f64,
    /// Show all modes with 1 Hz.
    pub fixed_frequency: bool,
}

impl ModalView {
    /// All shapes must have the same length.
    pub fn new(modes: Vec<Shape>) -> Option<Self> {
        let size = modes.first()?.real.len();
        let valid = |m: &Shape| {
            m.real.len() == size
                && (m.imaginary.is_empty() || m.imaginary.len() == size)
                && m.frequency.is_finite()
                && m.damping.is_none_or(f64::is_finite)
                && m.real.iter().chain(&m.imaginary).all(|v| v.is_finite())
        };
        modes.iter().all(valid).then_some(Self {
            modes,
            mode: 0,
            amplitude: 1.,
            speed: 1.,
            fixed_frequency: false,
        })
    }

    /// Select a mode. The first mode has the number 1. The number stays in the range.
    pub fn select(&mut self, mode: usize) {
        self.mode = mode.clamp(1, self.modes.len()) - 1;
    }

    pub fn mode(&self) -> usize {
        self.mode + 1
    }

    pub fn set_amplitude(&mut self, amplitude: f64) {
        self.amplitude = amplitude.max(0.);
    }

    pub fn set_speed(&mut self, factor: f64) {
        self.speed = factor.max(0.);
    }

    /// The panel of `ChModalVisualSystemIrrlicht`: the number, frequency and damping ratio of the mode, the amplitude and
    /// the speed factor. With `compiled_quirks` the text has no damping ratio: `UpdateModes` stores the ratios and then
    /// calls the overload that clears them (ChModalVisualSystemIrrlicht.h:389-390 and 373).
    pub fn panel(&self, compiled_quirks: bool) -> [String; 3] {
        let m = &self.modes[self.mode];
        let mut text = format!("n = {}\nf = {}", self.mode(), general(m.frequency, 3));
        if let Some(damping) = m.damping.filter(|_| !compiled_quirks) {
            text += &format!("\nz = {}", general(damping, 2));
        }
        [text, general(self.amplitude, 6), general(self.speed, 6)]
    }

    /// Increment of the state at a time, for `ChAssembly::IntStateIncrement`. The shape has a unit
    /// norm. A zero shape has no motion.
    pub fn increment(&self, time: f64) -> Vec<f64> {
        let m = &self.modes[self.mode];
        let square: f64 = m.real.iter().chain(&m.imaginary).map(|v| v * v).sum();
        let norm = square.sqrt();
        let scale = if norm > 0. { self.amplitude / norm } else { 0. };
        let frequency = if self.fixed_frequency {
            1.
        } else {
            m.frequency
        };
        let (sin, cos) = (TAU * frequency * self.speed * time).sin_cos();
        let other = m.imaginary.iter().copied().chain(std::iter::repeat(0.));
        let parts = m.real.iter().zip(other);
        parts.map(|(a, b)| scale * (a * sin + b * cos)).collect()
    }
}

/// `ChBody::IntStateIncrement`: a translation in the world and a rotation vector in the body.
pub fn increment_pose(pose: Frame, d: &[f64; 6]) -> Option<Frame> {
    let turn = Quat::from_rotation_vector(Vec3::new(d[3], d[4], d[5]))?;
    let position = pose.position + Vec3::new(d[0], d[1], d[2]);
    Some(Frame::new(position, pose.rotation * turn))
}

/// Quantities of [FlexibleBody], in the order of `ChFfrfVisualizationVSG::DataType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd)]
#[repr(u8)]
pub enum Quantity {
    None,
    Displacement,
    VonMises,
    BeamTx,
    BeamTy,
    BeamTz,
    BeamMx,
    BeamMy,
    BeamMz,
}

impl Quantity {
    pub const ALL: [Self; 9] = [
        Self::None,
        Self::Displacement,
        Self::VonMises,
        Self::BeamTx,
        Self::BeamTy,
        Self::BeamTz,
        Self::BeamMx,
        Self::BeamMy,
        Self::BeamMz,
    ];
}

/// `ChFfrfBeamRecovery`: an Euler beam of a reduced body.
#[derive(Clone, Debug)]
pub struct BeamData {
    pub nodes: [usize; 2],
    /// Element axes in the body frame.
    pub rotation: Quat,
    /// 12 by 12, in element axes.
    pub stiffness: Vec<f64>,
    /// Lines of the section, or empty for a circle.
    pub section: Vec<SectionLine>,
}

/// Data of the reduction of a flexible body, from `ChFfrfReductionResult`.
#[derive(Clone, Debug, Default)]
pub struct FlexibleData {
    /// Reference positions in the body frame.
    pub positions: Vec<Vec3>,
    /// First row of each node in `psi` and the number of rows. A node has 3 or 6 rows.
    pub offsets: Vec<usize>,
    /// Recovery basis, row by row.
    pub psi: Vec<f64>,
    /// Number of elastic coordinates.
    pub coordinates: usize,
    pub surface: Vec<[usize; 3]>,
    /// Nodes of tetrahedra and their 6 by 12 stress operators.
    pub solids: Vec<([usize; 4], Vec<f64>)>,
    pub beams: Vec<BeamData>,
}

struct Tube {
    data: BeamData,
    points: Vec<Vec3>,
    first: usize,
}

/// `ChFfrfVisualizationVSG`: the surface and the beams of a reduced flexible body.
pub struct FlexibleBody {
    data: FlexibleData,
    /// Node of each surface vertex.
    vertices: Vec<usize>,
    /// Solids next to the surface, with the vertices of their nodes.
    solids: Vec<(usize, [Option<usize>; 4])>,
    tubes: Vec<Tube>,
    sections: usize,
    count: usize,
    triangles: Vec<[u32; 3]>,
}

/// World positions and values of the vertices of a [FlexibleBody].
#[derive(Clone, Debug, PartialEq)]
pub struct Shown {
    pub positions: Vec<Vec3>,
    pub values: Vec<Option<f64>>,
}

impl FlexibleBody {
    /// SECTIONS is the number of sections along each beam.
    pub fn new(data: FlexibleData, sections: usize) -> Option<Self> {
        let n = data.positions.len();
        let width = |i: usize| data.offsets.get(i + 1)?.checked_sub(data.offsets[i]);
        let rows = *data.offsets.last()?;
        let is = |i: usize, size: usize| i < n && width(i) == Some(size);
        let valid = data.offsets.len() == n + 1
            && (0..n).all(|i| is(i, 3) || is(i, 6))
            && data.psi.len() == rows.checked_mul(data.coordinates)?
            && data.psi.iter().all(|v| v.is_finite())
            && data.surface.iter().flatten().all(|&i| i < n)
            && data
                .solids
                .iter()
                .all(|(ids, s)| s.len() == 72 && ids.iter().all(|&i| is(i, 3)))
            && data.beams.iter().all(|b| {
                b.stiffness.len() == 144
                    && b.nodes.iter().all(|&i| is(i, 6))
                    && data.positions[b.nodes[0]] != data.positions[b.nodes[1]]
            });
        if !valid || !(2..=1000).contains(&sections) {
            return None;
        }
        let mut vertex = vec![None; n];
        let mut vertices = vec![];
        for &i in data.surface.iter().flatten() {
            vertex[i].get_or_insert_with(|| {
                vertices.push(i);
                vertices.len() - 1
            });
        }
        let on_surface = |t: &[usize; 3]| t.map(|i| vertex[i].unwrap_or_default() as u32);
        let mut triangles: Vec<_> = data.surface.iter().map(on_surface).collect();
        let near = data.solids.iter().enumerate().filter_map(|(k, (ids, _))| {
            let corners = ids.map(|i| vertex[i]);
            corners.iter().any(Option::is_some).then_some((k, corners))
        });
        let solids = near.collect();

        // A beam without a section shape is a tube with 1/200 of the body size as its radius.
        let first = *data.positions.first()?;
        let (low, high) = data
            .positions
            .iter()
            .fold((first, first), |(low, high), p| {
                let pick = |f: fn(f64, f64) -> f64, a: Vec3| {
                    Vec3::new(f(a.x, p.x), f(a.y, p.y), f(a.z, p.z))
                };
                (pick(f64::min, low), pick(f64::max, high))
            });
        let circle = circular_section((high - low).norm() / 200., 12);
        let mut count = vertices.len();
        let mut tubes = vec![];
        for beam in &data.beams {
            let lines = if beam.section.is_empty() {
                &circle
            } else {
                &beam.section
            };
            let points: Vec<Vec3> = lines.iter().flat_map(|l| l.points.clone()).collect();
            for k in 0..sections - 1 {
                let mut a = (count + k * points.len()) as u32;
                for line in lines {
                    for i in (a..).take(line.points.len().saturating_sub(1)) {
                        let next = i + points.len() as u32;
                        triangles.push([i, i + 1, next + 1]);
                        triangles.push([i, next + 1, next]);
                    }
                    a += line.points.len() as u32;
                }
            }
            let first = count;
            count += sections * points.len();
            tubes.push(Tube {
                data: beam.clone(),
                points,
                first,
            });
        }
        Some(Self {
            data,
            vertices,
            solids,
            tubes,
            sections,
            count,
            triangles,
        })
    }

    pub fn triangles(&self) -> &[[u32; 3]] {
        &self.triangles
    }

    /// The display mesh with a color for each value and the range of the colors. A vertex without a
    /// value has the PLAIN color.
    pub fn surface(
        &self,
        shown: Shown,
        range: Option<[f64; 2]>,
        colormap: Colormap,
        plain: Color,
    ) -> (Surface, [f64; 2]) {
        let values = shown.values.iter().copied();
        let [low, high] = range.unwrap_or_else(|| automatic_range(values.clone().flatten()));
        let color = |v: Option<f64>| v.map_or(plain, |v| colormap.sample_range(v, low, high));
        let surface = Surface {
            positions: shown.positions,
            colors: values.map(color).collect(),
            triangles: self.triangles.clone(),
            ..Surface::default()
        };
        (surface, [low, high])
    }

    /// Positions and values for a body frame and elastic coordinates. SCALE enlarges the
    /// deformation.
    pub fn show(&self, frame: Frame, q: &[f64], quantity: Quantity, scale: f64) -> Option<Shown> {
        let n = self.data.coordinates;
        if q.len() != n || !scale.is_finite() || q.iter().any(|v| !v.is_finite()) {
            return None;
        }
        let row = |k: usize| -> f64 {
            let psi = &self.data.psi[k * n..(k + 1) * n];
            psi.iter().zip(q).map(|(a, b)| a * b).sum()
        };
        let vector = |k: usize| Vec3::new(row(k), row(k + 1), row(k + 2));
        let translation = |node: usize| vector(self.data.offsets[node]);
        let mut positions = vec![Vec3::ZERO; self.count];
        let mut values = vec![None; self.count];
        for (i, &node) in self.vertices.iter().enumerate() {
            let u = translation(node);
            positions[i] = frame.transform_point(self.data.positions[node] + scale * u);
            if quantity == Quantity::Displacement {
                values[i] = Some(u.norm());
            }
        }
        if quantity == Quantity::VonMises {
            let mut sums = vec![(0., 0u32); self.vertices.len()];
            for &(k, corners) in &self.solids {
                let (ids, stress) = &self.data.solids[k];
                let local = ids.map(&translation).map(|u| [u.x, u.y, u.z]);
                let local = local.as_flattened();
                let s: [f64; 6] = std::array::from_fn(|i| {
                    let row = &stress[12 * i..12 * (i + 1)];
                    row.iter().zip(local).map(|(a, b)| a * b).sum()
                });
                let square = |a: f64| a * a;
                let normal = square(s[0] - s[1]) + square(s[1] - s[2]) + square(s[2] - s[0]);
                let shear = square(s[3]) + square(s[4]) + square(s[5]);
                let value = (0.5 * normal + 3. * shear).sqrt();
                for i in corners.into_iter().flatten() {
                    sums[i].0 += value;
                    sums[i].1 += 1;
                }
            }
            for (value, (sum, count)) in values.iter_mut().zip(sums) {
                *value = (count > 0).then(|| sum / f64::from(count));
            }
        }
        for tube in &self.tubes {
            let rows = tube.data.nodes.map(|i| self.data.offsets[i]);
            let ends = rows.map(|k| [vector(k), vector(k + 3)]);
            self.tube(
                tube,
                ends,
                frame,
                quantity,
                scale,
                &mut positions,
                &mut values,
            )?;
        }
        Some(Shown { positions, values })
    }

    /// Sections of a beam from the cubic shape functions of the Euler element.
    #[allow(clippy::too_many_arguments)]
    fn tube(
        &self,
        tube: &Tube,
        ends: [[Vec3; 2]; 2],
        frame: Frame,
        quantity: Quantity,
        scale: f64,
        positions: &mut [Vec3],
        values: &mut [Option<f64>],
    ) -> Option<()> {
        let axes = tube.data.rotation;
        let [[ua, ta], [ub, tb]] = ends.map(|e| e.map(|v| axes.conjugate().rotate(v)));
        let [xa, xb] = tube.data.nodes.map(|i| self.data.positions[i]);
        let length = (xb - xa).norm();
        let loads = if quantity >= Quantity::BeamTx {
            Some(tube.data.end_loads(ends)?)
        } else {
            None
        };
        for k in 0..self.sections {
            let x = k as f64 / (self.sections - 1) as f64;
            let h1 = 1. - 3. * x * x + 2. * x * x * x;
            let h2 = x - 2. * x * x + x * x * x;
            let h3 = 3. * x * x - 2. * x * x * x;
            let h4 = -x * x + x * x * x;
            let d1 = (-6. * x + 6. * x * x) / length;
            let d2 = 1. - 4. * x + 3. * x * x;
            let d4 = -2. * x + 3. * x * x;
            let w = Vec3::new(
                (1. - x) * ua.x + x * ub.x,
                h1 * ua.y + h2 * length * ta.z + h3 * ub.y + h4 * length * tb.z,
                h1 * ua.z - h2 * length * ta.y + h3 * ub.z - h4 * length * tb.y,
            );
            let theta = Vec3::new(
                (1. - x) * ta.x + x * tb.x,
                -(d1 * ua.z - d2 * ta.y - d1 * ub.z - d4 * tb.y),
                d1 * ua.y + d2 * ta.z - d1 * ub.y + d4 * tb.z,
            );
            let center = xa + x * (xb - xa) + axes.rotate(scale * w);
            let center = frame.transform_point(center);
            let section = frame.rotation * axes * Quat::from_rotation_vector(scale * theta)?;
            let value = match (quantity, &loads) {
                (Quantity::Displacement, _) => Some(w.norm()),
                (_, Some([a, b])) => {
                    let i = quantity as usize - Quantity::BeamTx as usize;
                    Some(-a[i] * (1. - x) + b[i] * x)
                }
                _ => None,
            };
            for (i, &p) in tube.points.iter().enumerate() {
                let at = tube.first + k * tube.points.len() + i;
                positions[at] = center + section.rotate(p);
                values[at] = value;
            }
        }
        Some(())
    }
}

impl BeamData {
    /// `ChFfrfBeamRecovery::Recover` ([crate::ffrf::reduction::BeamRecovery::recover]): force and moment at both
    /// ends in their section axes, from the displacement and the rotation vector of the end nodes in body axes.
    fn end_loads(&self, ends: [[Vec3; 2]; 2]) -> Option<[[f64; 6]; 2]> {
        let mut stiffness = [[0.; 12]; 12];
        if self.stiffness.len() != 144 {
            return None;
        }
        stiffness
            .as_flattened_mut()
            .copy_from_slice(&self.stiffness);
        let recovery = crate::ffrf::reduction::BeamRecovery {
            element_index: 0,
            node_a: self.nodes[0] as u32,
            node_b: self.nodes[1] as u32,
            reference_rotation: self.rotation,
            stiffness,
            section_shape: Vec::new(),
        };
        let parts = ends.map(|e| e.map(|v| [v.x, v.y, v.z]));
        let u: &[f64; 12] = parts.as_flattened().as_flattened().try_into().ok()?;
        let r = recovery.recover(&Frame::IDENTITY, u).ok()?;
        Some([r.end_a, r.end_b].map(|w| {
            let (f, m) = (w.force, w.torque);
            [f.x, f.y, f.z, m.x, m.y, m.z]
        }))
    }
}

/// Range of a color map that has zero and all values, or 0 to 1 without other values.
pub fn automatic_range(values: impl IntoIterator<Item = f64>) -> [f64; 2] {
    let [low, high] = values
        .into_iter()
        .fold([0., 0.], |[low, high]: [f64; 2], v| {
            [low.min(v), high.max(v)]
        });
    if high > low {
        [low, high]
    } else {
        [0., 1.]
    }
}
