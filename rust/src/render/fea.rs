// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Display meshes of finite elements with colored values, after `ChVisualShapeFEA`.
use super::shapes::Geometry;
use crate::{
    color::{Color, Colormap},
    math::{Frame, Vec3},
};
use std::f64::consts::TAU;

/// One line of a beam section in its YZ plane, with a normal for each point.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionLine {
    pub points: Vec<Vec3>,
    pub normals: Vec<Vec3>,
}

/// `ChBeamSectionShapeCircular`.
pub fn circular_section(radius: f64, resolution: usize) -> Vec<SectionLine> {
    let normal = |i: usize| {
        let (s, c) = (TAU * (i as f64 / resolution as f64)).sin_cos();
        Vec3::new(0., c, s)
    };
    let normals: Vec<_> = (0..=resolution).map(normal).collect();
    vec![SectionLine {
        points: normals.iter().map(|&n| n * radius).collect(),
        normals,
    }]
}

/// `ChBeamSectionShapeRectangular`.
pub fn rectangular_section(y: f64, z: f64) -> Vec<SectionLine> {
    let corners = [(-1., -1.), (1., -1.), (1., 1.), (-1., 1.)];
    let corner = |i: usize| {
        let (a, b) = corners[i % 4];
        Vec3::new(0., 0.5 * a * y, 0.5 * b * z)
    };
    let normals = [-Vec3::Z, Vec3::Y, Vec3::Z, -Vec3::Y];
    let side = |(i, &n): (usize, &Vec3)| SectionLine {
        points: vec![corner(i), corner(i + 1)],
        normals: vec![n; 2],
    };
    normals.iter().enumerate().map(side).collect()
}

/// `ChBeamSectionShapePolyline`: normals from central differences, with
/// the C++ arithmetic. A line of fewer than two points or a zero chord
/// (a division by zero in C++) gives `None`.
pub fn polyline_section(lines: &[Vec<Vec3>]) -> Option<Vec<SectionLine>> {
    let line = |points: &Vec<Vec3>| {
        let last = points.len().checked_sub(1).filter(|&n| n > 0)?;
        let normal = |i: usize| {
            let d = points[(i + 1).min(last)] - points[i.saturating_sub(1)];
            let len = (d.y * d.y + d.z * d.z).sqrt();
            (len > 0.).then(|| Vec3::new(0., -d.z / len, d.y / len))
        };
        let normals = (0..=last).map(normal).collect::<Option<Vec<_>>>()?;
        Some(SectionLine {
            points: points.clone(),
            normals,
        })
    };
    lines.iter().map(line).collect()
}

/// State of a node.
#[derive(Clone, Copy, Debug, Default)]
pub struct Node {
    pub position: Vec3,
    pub reference: Vec3,
    pub speed: Vec3,
    pub acceleration: Vec3,
    /// Pressure, temperature or another field of a Poisson problem.
    pub field: f64,
}

/// `ChVisualShapeFEA::DataType`, in its order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum DataType {
    None,
    Surface,
    ContactSurfaces,
    LoadSurfaces,
    DisplacementNorm,
    DisplacementX,
    DisplacementY,
    DisplacementZ,
    SpeedNorm,
    SpeedX,
    SpeedY,
    SpeedZ,
    AccelerationNorm,
    AccelerationX,
    AccelerationY,
    AccelerationZ,
    StrainVonMises,
    StressVonMises,
    StrainHydrostatic,
    StressHydrostatic,
    BeamMx,
    BeamMy,
    BeamMz,
    BeamTx,
    BeamTy,
    BeamTz,
    Field,
    CableAxial,
    CableBending,
}

impl DataType {
    pub const ALL: [Self; 29] = {
        use DataType::*;
        [
            None,
            Surface,
            ContactSurfaces,
            LoadSurfaces,
            DisplacementNorm,
            DisplacementX,
            DisplacementY,
            DisplacementZ,
            SpeedNorm,
            SpeedX,
            SpeedY,
            SpeedZ,
            AccelerationNorm,
            AccelerationX,
            AccelerationY,
            AccelerationZ,
            StrainVonMises,
            StressVonMises,
            StrainHydrostatic,
            StressHydrostatic,
            BeamMx,
            BeamMy,
            BeamMz,
            BeamTx,
            BeamTy,
            BeamTz,
            Field,
            CableAxial,
            CableBending,
        ]
    };

    /// The value at a node of a solid element. TENSORS holds the four element values of a linear
    /// tetrahedron, from the von Mises strain to the hydrostatic stress.
    pub fn node_value(self, n: &Node, tensors: Option<&[f64; 4]>) -> Option<f64> {
        let part =
            |v: Vec3, first: Self| [v.norm(), v.x, v.y, v.z][(self as usize - first as usize) % 4];
        Some(match self {
            Self::DisplacementNorm
            | Self::DisplacementX
            | Self::DisplacementY
            | Self::DisplacementZ => part(n.position - n.reference, Self::DisplacementNorm),
            Self::SpeedNorm | Self::SpeedX | Self::SpeedY | Self::SpeedZ => {
                part(n.speed, Self::SpeedNorm)
            }
            Self::AccelerationNorm
            | Self::AccelerationX
            | Self::AccelerationY
            | Self::AccelerationZ => part(n.acceleration, Self::AccelerationNorm),
            Self::StrainVonMises
            | Self::StressVonMises
            | Self::StrainHydrostatic
            | Self::StressHydrostatic => {
                tensors.map_or(0., |t| t[self as usize - Self::StrainVonMises as usize])
            }
            Self::Field => n.field,
            _ => return None,
        })
    }
}

/// An element, or a face of a contact or load surface.
#[derive(Clone, Debug)]
pub enum Element<'a> {
    /// Corner nodes and the element values of [DataType::node_value].
    Tetrahedron([usize; 4], Option<[f64; 4]>),
    Hexahedron([usize; 8]),
    /// Section frames at equal distances along a beam, with the selected value at each.
    Beam {
        frames: &'a [Frame],
        values: &'a [f64],
        section: &'a [SectionLine],
    },
    /// Points on the middle surface of a shell. A triangle has RESOLUTION points on each side and
    /// one less in each next row, a quadrilateral has RESOLUTION rows. Values are optional.
    Shell {
        triangle: bool,
        resolution: usize,
        points: &'a [Vec3],
        values: &'a [f64],
    },
    Face([Vec3; 3]),
}

/// Settings of a display mesh. The defaults are those of `ChVisualShapeFEA`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub data: DataType,
    pub colormap: Colormap,
    pub range: [f64; 2],
    pub color: Color,
    pub smooth: bool,
    /// Draw solid elements smaller by this factor.
    pub shrink: Option<f64>,
    /// Draw solid elements at the reference positions.
    pub undeformed: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            data: DataType::Surface,
            colormap: Colormap::Jet,
            range: [0., 1.],
            color: Color::WHITE,
            smooth: false,
            shrink: None,
            undeformed: false,
        }
    }
}

/// Triangles with separate indices of the normals, as in `ChTriangleMeshConnected`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Surface {
    pub positions: Vec<Vec3>,
    pub colors: Vec<Color>,
    pub triangles: Vec<[u32; 3]>,
    /// Empty for flat triangles.
    pub normals: Vec<Vec3>,
    pub normal_triangles: Vec<[u32; 3]>,
}

const TETRAHEDRON: [[u32; 3]; 4] = [[0, 1, 2], [1, 3, 2], [2, 3, 0], [3, 1, 0]];
const HEXAHEDRON: [[u32; 3]; 12] = [
    [0, 2, 1],
    [0, 3, 2],
    [4, 5, 6],
    [4, 6, 7],
    [0, 7, 3],
    [0, 4, 7],
    [0, 5, 4],
    [0, 1, 5],
    [3, 7, 6],
    [3, 6, 2],
    [2, 5, 1],
    [2, 6, 5],
];
/// Normals of a hexahedron: the corners share them on two sides only.
const HEXAHEDRON_NORMALS: [[u32; 3]; 12] = [
    [0, 2, 1],
    [0, 3, 2],
    [4, 5, 6],
    [4, 6, 7],
    [8, 9, 10],
    [8, 11, 9],
    [12, 13, 14],
    [12, 15, 13],
    [16, 18, 17],
    [16, 17, 19],
    [20, 21, 23],
    [20, 22, 21],
];

/// Build the display mesh of elements.
///
/// The C++ stops the smoothing of all elements at the first beam or triangular shell, so its
/// solids have zero normals in a mixed mesh. Here each element has its normals. A smooth face of a
/// surface has its own normal, where the C++ writes the index of another triangle.
pub fn surface(nodes: &[Node], elements: &[Element], s: &Settings) -> Option<Surface> {
    let valid = s.range[0] < s.range[1];
    if !valid || s.shrink.is_some_and(|f| !(0. ..=1.).contains(&f)) {
        return None;
    }
    let mut out = Surface::default();
    if s.data == DataType::None {
        return Some(out);
    }
    let shade = |v: f64| s.colormap.sample_range(v, s.range[0], s.range[1]);
    let faces = matches!(s.data, DataType::ContactSurfaces | DataType::LoadSurfaces);
    for element in elements {
        if faces != matches!(element, Element::Face(_)) {
            continue;
        }
        let first = out.positions.len() as u32;
        let first_normal = out.normals.len() as u32;
        let first_triangle = out.triangles.len();
        let mut solid = |ids: &[usize], tensors: Option<&[f64; 4]>, faces: &[[u32; 3]]| {
            let corners: Option<Vec<&Node>> = ids.iter().map(|&i| nodes.get(i)).collect();
            let corners = corners?;
            let place = |n: &Node| {
                if s.undeformed {
                    n.reference
                } else {
                    n.position
                }
            };
            let sum = corners.iter().fold(Vec3::ZERO, |sum, n| sum + place(n));
            let center = sum / corners.len() as f64;
            for n in corners {
                let p = place(n);
                out.positions
                    .push(s.shrink.map_or(p, |f| center + f * (p - center)));
                let value = s.data.node_value(n, tensors);
                out.colors.push(value.map_or(s.color, shade));
            }
            out.triangles
                .extend(faces.iter().map(|t| t.map(|i| i + first)));
            Some(())
        };
        // Triangles of normals that are averages over the faces.
        let mut average: Vec<[u32; 3]> = vec![];
        match *element {
            Element::Tetrahedron(ids, ref tensors) => {
                solid(&ids, tensors.as_ref(), &TETRAHEDRON)?;
                average = (0..4).map(|i| [i; 3]).collect();
            }
            Element::Hexahedron(ids) => {
                solid(&ids, None, &HEXAHEDRON)?;
                average = HEXAHEDRON_NORMALS.to_vec();
            }
            Element::Beam {
                frames,
                values,
                section,
            } => {
                if frames.len() < 2 || (!values.is_empty() && values.len() != frames.len()) {
                    return None;
                }
                let count: usize = section.iter().map(|l| l.points.len()).sum();
                for (k, frame) in frames.iter().enumerate() {
                    let value = values.get(k).copied().unwrap_or(0.);
                    let plain = s.data == DataType::Surface;
                    let color = if plain { s.color } else { shade(value) };
                    let mut start = first + (k * count) as u32;
                    for line in section {
                        for (&p, &n) in line.points.iter().zip(&line.normals) {
                            out.positions.push(frame.transform_point(p));
                            out.colors.push(color);
                            if s.smooth {
                                out.normals.push(frame.transform_direction(n));
                            }
                        }
                        let below = count as u32;
                        for i in (start..).take(line.points.len().saturating_sub(1)) {
                            if k > 0 {
                                let a = i - below;
                                out.triangles.push([a, i + 1, i]);
                                out.triangles.push([a, a + 1, i + 1]);
                            }
                        }
                        start += line.points.len() as u32;
                    }
                }
                if s.smooth {
                    let shift = |i: u32| i - first + first_normal;
                    let normals = out.triangles[first_triangle..].iter();
                    out.normal_triangles.extend(normals.map(|t| t.map(shift)));
                }
            }
            Element::Shell {
                triangle,
                resolution: n,
                points,
                values,
            } => {
                let count = if triangle { n * (n + 1) / 2 } else { n * n };
                let colored = s.data == DataType::SpeedNorm && !values.is_empty();
                if n < 2 || points.len() != count || (colored && values.len() != count) {
                    return None;
                }
                out.positions.extend(points);
                out.colors.extend((0..count).map(|i| {
                    if colored {
                        shade(values[i])
                    } else {
                        Color::WHITE
                    }
                }));
                let mut at = 0;
                for i in 0..n as u32 {
                    let size = n as u32;
                    let row = if triangle { size - i } else { size };
                    for j in 0..row {
                        let next = at + row;
                        if triangle && i + 1 < size {
                            if j > 0 {
                                average.push([at, at - 1, next - 1]);
                                average.push([at - 1, at, next - 1]);
                            }
                            if j > 1 {
                                average.push([at - 1, next - 2, next - 1]);
                                average.push([at - 1, next - 1, next - 2]);
                            }
                        } else if !triangle && i > 0 && j > 0 {
                            average.push([at, at - size, at - 1]);
                            average.push([at - 1, at - size, at - size - 1]);
                        }
                        at += 1;
                    }
                }
                out.triangles
                    .extend(average.iter().map(|t| t.map(|i| i + first)));
            }
            Element::Face(points) => {
                out.positions.extend(points);
                out.colors.extend([s.color; 3]);
                out.triangles.push([first, first + 1, first + 2]);
                average.push([0; 3]);
            }
        }
        if s.smooth && !average.is_empty() {
            out.average(
                first_triangle,
                &average,
                matches!(element, Element::Shell { triangle: true, .. }),
            );
        }
    }
    Some(out)
}

impl Surface {
    /// Add normals that are the mean of the unit normals of their triangles. For a DOUBLE surface
    /// only the first triangle of each pair counts, because the second one has the opposite side.
    fn average(&mut self, first_triangle: usize, indices: &[[u32; 3]], double: bool) {
        let first = self.normals.len() as u32;
        let count = indices
            .iter()
            .flatten()
            .max()
            .map_or(0, |&i| i as usize + 1);
        let mut sums = vec![(Vec3::ZERO, 0u32); count];
        for (k, (t, ids)) in self.triangles[first_triangle..]
            .iter()
            .zip(indices)
            .enumerate()
        {
            if !(double && k % 2 == 1) {
                let [a, b, c] = t.map(|i| self.positions[i as usize]);
                let normal = (b - a).cross(c - a).normalized();
                for &i in ids {
                    sums[i as usize].0 += normal;
                    sums[i as usize].1 += 1;
                }
            }
        }
        let mean = |(sum, n): (Vec3, u32)| sum / f64::from(n.max(1));
        self.normals.extend(sums.into_iter().map(mean));
        self.normal_triangles
            .extend(indices.iter().map(|t| t.map(|i| i + first)));
    }

    /// Three vertices for each triangle, for a scene mesh that keeps its size while the values
    /// change.
    pub fn geometry(&self) -> (Geometry, Vec<[f32; 4]>) {
        let single = |v: Vec3| [v.x as f32, v.y as f32, v.z as f32];
        let count = 3 * self.triangles.len();
        let mut g = Geometry {
            positions: Vec::with_capacity(count),
            normals: Vec::with_capacity(count),
            uv: vec![[0.; 2]; count],
            indices: (0..count as u32).collect(),
        };
        let mut colors = Vec::with_capacity(count);
        for (k, t) in self.triangles.iter().enumerate() {
            let [a, b, c] = t.map(|i| self.positions[i as usize]);
            let flat = (b - a).cross(c - a).normalized();
            for (j, &i) in t.iter().enumerate() {
                let normal = match self.normal_triangles.get(k) {
                    Some(n) => self.normals[n[j] as usize].normalized(),
                    None => flat,
                };
                g.positions.push(single(self.positions[i as usize]));
                g.normals.push(single(normal));
                let c = self.colors[i as usize];
                colors.push([c.r, c.g, c.b, 1.]);
            }
        }
        (g, colors)
    }
}
