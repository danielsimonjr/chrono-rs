// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Portable, local-coordinate mesh buffers for ChIrrNodeShape::UpdateGlyphs.
use crate::{
    color::Color,
    math::{Frame, Vec3},
};

/// One draw mode per batch, following ChGlyphs. Vectors are stored in their
/// display coordinates. UpdateGlyphs does not use SetGlyphVectorLocal's rotation.
#[derive(Clone, Debug)]
pub enum Glyphs {
    Points(Vec<(Vec3, Color)>),
    Vectors(Vec<(Vec3, Vec3, Color)>),
    Frames(Vec<Frame>),
    /// Principal frames and signed eigenvalues.
    Tensors(Vec<(Frame, Vec3)>),
}

#[derive(Clone, Debug, PartialEq)]
pub struct GlyphBuffer {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub uv: Vec<[f32; 2]>,
    pub argb: Vec<u32>,
    pub indices: Vec<u32>,
    pub bounds: [[f32; 3]; 2],
    /// Wireframe implies both lighting and backface culling are off.
    pub wireframe: bool,
    pub zbuffer_hide: bool,
}

fn xyz(p: Vec3) -> [f32; 3] {
    [p.x as f32, p.y as f32, p.z as f32]
}

impl GlyphBuffer {
    fn vertex(&mut self, p: [f32; 3], n: [f32; 3], uv: [f32; 2], color: u32) -> Option<()> {
        for (i, x) in p.into_iter().enumerate() {
            if !x.is_finite() {
                return None;
            }
            self.bounds[0][i] = self.bounds[0][i].min(x);
            self.bounds[1][i] = self.bounds[1][i].max(x);
        }
        self.positions.push(p);
        self.normals.push(n);
        self.uv.push(uv);
        self.argb.push(color);
        Some(())
    }

    fn segment(&mut self, a: Vec3, b: Vec3, color: u32) -> Option<()> {
        for p in [a, b, b] {
            self.indices.push(self.positions.len() as u32);
            self.vertex(xyz(p), [1., 0., 0.], [0.; 2], color)?;
        }
        Some(())
    }

    fn axes(&mut self, frame: Frame, size: f64, eigenvalues: Option<Vec3>) -> Option<()> {
        let q = frame.rotation;
        if !q.is_finite() || (q.norm() - 1.).abs() > 1e-10 {
            return None;
        }
        let origin = frame.position;
        let v = eigenvalues.unwrap_or(Vec3::new(1., 1., 1.));
        for (axis, e, color) in [
            (Vec3::X, v.x, 0xffff0000),
            (Vec3::Y, v.y, 0xff00ff00),
            (Vec3::Z, v.z, 0xff0000ff),
        ] {
            let d = q.rotate(axis * size * e);
            let start = if eigenvalues.is_some() {
                origin - d
            } else {
                origin
            };
            self.segment(start, origin + d, color)?;
        }
        Some(())
    }

    fn cube(&mut self, p: Vec3, size: f64, color: u32) -> Option<()> {
        let center = xyz(p);
        let half = (size * 0.5) as f32;
        // Each face has separate vertices, a constant normal and its own UV square.
        for (axis, u, v) in [(2, 0, 1), (0, 1, 2), (1, 0, 2)] {
            for positive in [false, true] {
                let offset = self.positions.len() as u32;
                let mut n = [0.; 3];
                n[axis] = if positive { 1. } else { -1. };
                for uv in [[0., 0.], [0., 1.], [1., 1.], [1., 0.]] {
                    let mut point = center;
                    point[axis] += n[axis] * half;
                    point[u] += (2. * uv[0] - 1.) * half;
                    point[v] += (2. * uv[1] - 1.) * half;
                    self.vertex(point, n, uv, color)?;
                }
                let face = if positive != (axis == 1) {
                    [0, 1, 2, 0, 2, 3]
                } else {
                    [0, 2, 1, 0, 3, 2]
                };
                self.indices.extend(face.map(|i| offset + i));
            }
        }
        Some(())
    }
}

impl Glyphs {
    /// Build a fresh buffer of at most 65536 vertices. Chrono defaults to
    /// size 0.002, vector scale 0.1 and depth testing enabled. Size specifies
    /// cube edge length or axis length, independent of the vector scale.
    pub fn irrlicht(
        &self,
        size: f64,
        vector_scale: f64,
        zbuffer_hide: bool,
    ) -> Option<GlyphBuffer> {
        if !size.is_finite() || size < 0. || !vector_scale.is_finite() {
            return None;
        }
        let (n, width) = match self {
            Self::Points(g) => (g.len(), 24),
            Self::Vectors(g) => (g.len(), 3),
            Self::Frames(g) => (g.len(), 9),
            Self::Tensors(g) => (g.len(), 9),
        };
        if n > 65536 / width {
            return None;
        }
        let count = n * width;
        let wireframe = width != 24;
        let mut out = GlyphBuffer {
            positions: Vec::with_capacity(count),
            normals: Vec::with_capacity(count),
            uv: Vec::with_capacity(count),
            argb: Vec::with_capacity(count),
            indices: Vec::with_capacity(if wireframe { count } else { 36 * n }),
            bounds: if count == 0 {
                [[0.; 3]; 2]
            } else {
                [[f32::INFINITY; 3], [f32::NEG_INFINITY; 3]]
            },
            wireframe,
            zbuffer_hide,
        };
        match self {
            Self::Points(g) => {
                for &(p, color) in g {
                    out.cube(p, size, color.irrlicht_argb()?)?;
                }
            }
            Self::Vectors(g) => {
                for &(p, v, color) in g {
                    out.segment(p, p + v * vector_scale, color.irrlicht_argb()?)?;
                }
            }
            Self::Frames(g) => {
                for &frame in g {
                    out.axes(frame, size, None)?;
                }
            }
            Self::Tensors(g) => {
                for &(frame, values) in g {
                    out.axes(frame, size, Some(values))?;
                }
            }
        }
        Some(out)
    }
}
