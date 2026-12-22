// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! CPU vertex and index generation for ChIrrNodeShape::UpdateSurface.
use super::{axis, NurbsSurface, Vec3};
use crate::color::Color;

/// One snapshot of a local, double-sided Irrlicht surface. Texture coordinates
/// are uniformly zero and color is shared. Wireframe uses `[a,a,b]` index
/// triples to draw segments, so these buffers must not be used for collision.
#[derive(Clone, Debug)]
pub struct DisplaySurface {
    pub resolution: [usize; 2],
    pub wireframe: bool,
    pub argb: u32,
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
    /// Sampled min and max in the display buffer.
    pub bounds: [[f32; 3]; 2],
}

fn xyz(point: Vec3) -> Option<[f32; 3]> {
    let p = [point.x as f32, point.y as f32, point.z as f32];
    p.iter().all(|v| v.is_finite()).then_some(p)
}

impl NurbsSurface {
    /// Update a control point and optionally its weight. Neither is changed
    /// if the point, indices, or weight are invalid.
    pub fn set_control(&mut self, i: usize, j: usize, point: Vec3, weight: Option<f64>) -> bool {
        if i >= self.size()[0]
            || j >= self.columns
            || !point.is_finite()
            || weight.is_some_and(|w| !w.is_finite() || w <= 0.)
        {
            return false;
        }
        let k = i * self.columns + j;
        self.points[k] = point;
        if let Some(w) = weight {
            self.weights[k] = w;
        }
        true
    }

    // Match the C++ rational accumulation order before finite differencing.
    // Evaluate first sums weights in V-major order, then multiplies each
    // normalized basis by its control point in U-major order.
    fn display_point(&self, u: f64, v: f64) -> Option<Vec3> {
        let (i, x) = axis(&self.u, u, 0)?;
        let (j, y) = axis(&self.v, v, 0)?;
        let index = |a: usize, b: usize| (i + a) * self.columns + j + b;
        let mut w = 0.;
        for (b, &vb) in y[0].iter().enumerate() {
            for (a, &ua) in x[0].iter().enumerate() {
                w += ua * vb * self.weights[index(a, b)];
            }
        }
        if w <= 0. || !w.is_finite() {
            return None;
        }
        let mut p = Vec3::ZERO;
        for (a, &ua) in x[0].iter().enumerate() {
            for (b, &vb) in y[0].iter().enumerate() {
                let k = index(a, b);
                p += self.points[k] * (ua * vb * self.weights[k] / w);
            }
        }
        p.is_finite().then_some(p)
    }

    /// ChSurface::GetNormal uses differences over 1e-8 in normalized UV
    /// and falls back to +X at a collapsed span. For analytic derivatives
    /// and explicit handling of singularities use [Self::normal].
    pub fn display_normal(&self, u: f64, v: f64) -> Option<Vec3> {
        let span = |x: f64| {
            if x > 0.5 {
                (x - 1e-8, x)
            } else {
                (x, x + 1e-8)
            }
        };
        let (a, b) = span(u);
        let (c, d) = span(v);
        let p = self.display_point(a, c)?;
        let n = (self.display_point(b, c)? - p).cross(self.display_point(a, d)? - p);
        let len = n.norm_squared().sqrt();
        if !len.is_finite() {
            return None;
        }
        Some(if len < f64::MIN_POSITIVE {
            Vec3::X
        } else {
            n * (1. / len)
        })
    }

    /// Build the filled grid or seven UV isolines of a ChVisualShapeSurface.
    /// Chrono's default resolution is `[5,5]`. The output is bounded to 65,536
    /// vertices and a separate degree-dependent work budget.
    pub fn irrlicht_surface(
        &self,
        resolution: [usize; 2],
        wireframe: bool,
        color: Color,
    ) -> Option<DisplaySurface> {
        let [u, v] = resolution;
        if ![color.r, color.g, color.b]
            .iter()
            .all(|c| (0.0..=1.0).contains(c))
            || !resolution.iter().all(|n| (1..=65536).contains(n))
        {
            return None;
        }
        let nu = 4 * u;
        let nv = if wireframe { 3 * v } else { 4 * v };
        let count = if wireframe {
            3 * (nu + 1) + 4 * (nv + 1)
        } else {
            (nu + 1).checked_mul(nv + 1)?
        };
        let width = self.u.degree().max(self.v.degree()) + 1;
        let evaluations = if wireframe { 1 } else { 4 };
        if count > 65536 || count > 16_777_216 / (width * width * evaluations) {
            return None;
        }
        let mut positions = Vec::with_capacity(count);
        let mut normals = Vec::with_capacity(count);
        let mut indices = Vec::with_capacity(if wireframe {
            (count - 7) * 3
        } else {
            nu * nv * 6
        });
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        let mut vertex = |u: f64, v: f64| {
            let p = xyz(self.display_point(u, v)?)?;
            let n = if wireframe {
                Vec3::X
            } else {
                self.display_normal(u, v)?
            };
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
            let k = positions.len() as u32;
            positions.push(p);
            normals.push(xyz(n)?);
            Some(k)
        };
        if wireframe {
            for (iso, sections, along_u) in [(3, nu, true), (4, nv, false)] {
                for i in 0..iso {
                    let s = i as f64 / (iso - 1) as f64;
                    for j in 0..=sections {
                        let t = j as f64 / sections as f64;
                        let k = if along_u {
                            vertex(t, s)?
                        } else {
                            vertex(s, t)?
                        };
                        if j > 0 {
                            indices.extend([k - 1, k - 1, k]);
                        }
                    }
                }
            }
        } else {
            let stride = (nu + 1) as u32;
            for j in 0..=nv {
                for i in 0..=nu {
                    let k = vertex(i as f64 / nu as f64, j as f64 / nv as f64)?;
                    if i > 0 && j > 0 {
                        let a = k - stride - 1;
                        indices.extend([k - 1, a, k, a, a + 1, k]);
                    }
                }
            }
        }
        // ToIrrlichtSColor truncates; Color::rgb24 rounds.
        let byte = |x: f32| (x * 255.) as u32;
        let argb = 0xff000000 | (byte(color.r) << 16) | (byte(color.g) << 8) | byte(color.b);
        Some(DisplaySurface {
            resolution,
            wireframe,
            argb,
            positions,
            normals,
            indices,
            bounds: [lo, hi],
        })
    }
}
