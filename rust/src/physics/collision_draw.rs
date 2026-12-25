//! Collision debug lines, in the order used by ChCollisionSystemBullet.
//! The line builder has no dependency on a graphics API.
use super::{Error, System};
use crate::{
    geometry::{scalar_point, Aabb},
    math::Vec3,
};
use std::sync::Arc;

/// Draw mesh and primitive wireframes.
pub const VIS_SHAPES: u8 = 1;
/// Draw world bounds including the scalar breaking threshold.
pub const VIS_AABB: u8 = 2;
/// Draw a normal at each reported contact.
pub const VIS_CONTACTS: u8 = 4;
const ALL: u8 = VIS_SHAPES | VIS_AABB | VIS_CONTACTS;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CollisionLine {
    pub from: Vec3,
    pub to: Vec3,
    /// RGB components in the unit interval.
    pub color: Vec3,
}

#[derive(Clone)]
pub struct VisualizationCallback {
    draw: Arc<dyn Fn(CollisionLine) + Send + Sync>,
    scale: f64,
    flags: u8,
}

impl std::fmt::Debug for VisualizationCallback {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("VisualizationCallback")
            .field("scale", &self.scale)
            .field("flags", &self.flags)
            .finish_non_exhaustive()
    }
}

impl VisualizationCallback {
    pub fn new(
        draw: impl Fn(CollisionLine) + Send + Sync + 'static,
        normal_scale: f64,
    ) -> Option<Self> {
        (normal_scale.is_finite() && (normal_scale as f32).is_finite()).then(|| Self {
            draw: Arc::new(draw),
            scale: normal_scale,
            flags: 0,
        })
    }
    pub fn normal_scale(&self) -> f64 {
        self.scale
    }
}

fn narrow(v: Vec3) -> Vec3 {
    Vec3::new(v.x as f32 as f64, v.y as f32 as f64, v.z as f32 as f64)
}

fn append(out: &mut Vec<CollisionLine>, from: Vec3, to: Vec3, color: Vec3) -> Result<(), Error> {
    if !from.is_finite() || !to.is_finite() || out.len() >= (i32::MAX as usize) / 9 {
        return Err(Error::InvalidBody);
    }
    out.try_reserve(1).map_err(|_| Error::InvalidBody)?;
    out.push(CollisionLine { from, to, color });
    Ok(())
}

// Reconstruct corners from the f32 center and half-extents, including
// rounding on asymmetric boxes. Each walk visits three distinct edges.
fn box_lines(out: &mut Vec<CollisionLine>, b: Aabb, threshold: f64) -> Result<(), Error> {
    let threshold = Vec3::new(threshold, threshold, threshold);
    let lo = narrow(b.min - narrow(threshold));
    let hi = narrow(b.max + narrow(threshold));
    let h = narrow(hi - lo) * 0.5;
    let c = narrow(hi + lo) * 0.5;
    let corner = |s: [f64; 3]| narrow(c + Vec3::new(h.x * s[0], h.y * s[1], h.z * s[2]));
    for mut signs in [[1., 1., 1.], [1., -1., -1.], [-1., 1., -1.], [-1., -1., 1.]] {
        for i in 0..3 {
            let a = corner(signs);
            signs[i] *= -1.;
            append(out, a, corner(signs), Vec3::X)?;
        }
    }
    Ok(())
}

impl System {
    /// Replace the line callback and reset its accumulated display modes.
    /// Checkpoints omit display state. Clones share the callback closure.
    pub fn register_visualization_callback(&mut self, callback: Option<VisualizationCallback>) {
        self.visualization = callback;
    }

    /// Draw registered modes at the current pose. Nonzero flags accumulate
    /// until the callback is replaced. Zero and no callback are no-ops.
    pub fn visualize(&mut self, flags: u8) -> Result<usize, Error> {
        let Some(callback) = self.visualization.as_ref() else {
            return Ok(0);
        };
        if flags == 0 {
            return Ok(0);
        }
        let mode = callback.flags | flags;
        let lines = self.collision_lines(mode, callback.scale)?;
        let callback = self.visualization.as_mut().ok_or(Error::InvalidBody)?;
        callback.flags = mode;
        for &line in &lines {
            (callback.draw)(line);
        }
        Ok(lines.len())
    }

    /// Draw a fresh query with an explicit bit mask. Contact normals start
    /// at the scalar witness on model B and point towards A. Mesh outlines
    /// use the reference frame, without sweep padding. Primitive outlines
    /// include the active collision envelope and preserve REF orientation.
    pub fn collision_lines(
        &mut self,
        flags: u8,
        normal_scale: f64,
    ) -> Result<Vec<CollisionLine>, Error> {
        let mut out = Vec::new();
        let scale = normal_scale as f32;
        if flags & !ALL != 0 || !scale.is_finite() {
            return Err(Error::InvalidBody);
        }
        if flags & VIS_CONTACTS != 0 {
            let nsc = self.nsc().is_some();
            let envelopes: Vec<_> = self.bodies.iter().map(|b| b.active_envelope(nsc)).collect();
            let (hits, slots) = self.contact_manifolds()?;
            for slot in slots {
                for index in 0..slot.indices.len() {
                    let hit = slot.witness(hits, index).ok_or(Error::InvalidBody)?;
                    let c = hit.contact;
                    let from = narrow(c.point_b - c.normal * envelopes[slot.b]);
                    let to = narrow(from - narrow(narrow(c.normal) * f64::from(scale)));
                    append(&mut out, from, to, Vec3::new(1., 1., 0.))?;
                }
            }
        }
        if flags & (VIS_SHAPES | VIS_AABB) != 0 {
            for (id, b) in self.bodies.iter().enumerate() {
                let Some(bounds) = self.model_bounds(id, false)? else {
                    continue;
                };
                if flags & VIS_SHAPES != 0 {
                    let white = Vec3::new(1., 1., 1.);
                    let frame = b.collision_frame();
                    if let Some(mesh) = &b.mesh {
                        let point = scalar_point(frame).ok_or(Error::InvalidBody)?;
                        for face in mesh.faces().iter().rev() {
                            let [a, b, c] = face.map(|i| point(mesh.vertices()[i]));
                            for (start, end) in [(a, b), (b, c), (c, a)] {
                                append(&mut out, start, end, white)?;
                            }
                        }
                    } else {
                        // The optimized sphere contact frame omits rotation.
                        // Its meridians still rotate with the reference frame.
                        let (shape, _) = b.primitive().ok_or(Error::InvalidBody)?;
                        let env = b.active_envelope(self.nsc().is_some()) as f32;
                        let edges = shape
                            .wireframe(frame, env, b.scalar_margin() as f32)
                            .ok_or(Error::InvalidBody)?;
                        for [start, end] in edges {
                            append(&mut out, start, end, white)?;
                        }
                    }
                }
                if flags & VIS_AABB != 0 {
                    box_lines(&mut out, bounds, self.contact_breaking_threshold())?;
                }
            }
        }
        Ok(out)
    }
}
