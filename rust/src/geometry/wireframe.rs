/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2009 Erwin Coumans  http://bulletphysics.org

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

//! Altered Rust port of the primitive line walks in cbtIDebugDraw.h.
//! The order and f32 arithmetic are observable through the drawing callback.
use super::{
    scalar::{Core, Transform, V},
    Primitive,
};
use crate::math::{Frame, Vec3};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

const RAD: f32 = TAU / 360.;

// Both spheres and capsule ends use the same 30-degree half-sphere.
// Emit each meridian before the parallel segment ending at that vertex.
fn hemisphere(center: V, up: V, axis: V, radius: f32, line: &mut impl FnMut(V, V)) {
    let side = up.cross(axis);
    let limit = FRAC_PI_2 - 30. * RAD;
    let mut row = [center - up * radius; 7];
    for i in 0..5 {
        let th = -limit + (i as f32) * (2. * limit / 4.);
        let height = radius * th.sin();
        let radial = radius * th.cos();
        let mut previous = None;
        for (j, above) in row.iter_mut().enumerate() {
            let psi = -FRAC_PI_2 + (j as f32) * (PI / 6.);
            let p =
                center + axis * (radial * psi.cos()) + side * (radial * psi.sin()) + up * height;
            line(*above, p);
            if let Some(q) = previous {
                line(q, p);
            }
            if i == 4 {
                line(center + up * radius, p);
            }
            previous = Some(p);
            *above = p;
        }
    }
}

fn sides(t: &Transform, radius: f32, half: f32, line: &mut impl FnMut(V, V)) {
    for degrees in (0..360).step_by(30) {
        let a = degrees as f32 * RAD;
        let x = a.sin() * radius;
        let y = a.cos() * radius;
        line(t.apply(V(x, y, -half)), t.apply(V(x, y, half)));
    }
}

fn rim(center: V, normal: V, axis: V, radius: f32, line: &mut impl FnMut(V, V)) {
    let x = axis * radius;
    let y = normal.cross(axis) * radius;
    let mut previous = center + x;
    for i in 1..=36 {
        let angle = TAU * (i as f32) / 36.;
        let p = center + x * angle.cos() + y * angle.sin();
        line(previous, p);
        previous = p;
    }
}

impl Primitive {
    pub(crate) fn wireframe(
        self,
        frame: Frame,
        envelope: f32,
        margin: f32,
    ) -> Option<Vec<[Vec3; 2]>> {
        let t = Transform::new(frame)?;
        let [a, b, c] = t.rows;
        let x = V(a.0, b.0, c.0);
        let y = V(a.1, b.1, c.1);
        let z = V(a.2, b.2, c.2);
        let (core, m) = self
            .expanded(envelope.into())?
            .scalar_core(0., margin + envelope)?;
        let mut lines = Vec::new();
        let mut line = |a: V, b: V| lines.push([a.widened(), b.widened()]);
        match core {
            Core::Sphere => {
                hemisphere(t.origin, y, x, m, &mut line);
                hemisphere(t.origin, y, -x, m, &mut line);
            }
            Core::Box(h) => {
                let V(u, v, w) = h + V(m, m, m);
                let ring = |height| {
                    [
                        V(-u, -v, height),
                        V(u, -v, height),
                        V(u, v, height),
                        V(-u, v, height),
                    ]
                    .map(|p| t.apply(p))
                };
                let bottom = ring(-w);
                let top = ring(w);
                for i in 0..4 {
                    line(bottom[i], bottom[(i + 1) % 4]);
                }
                for i in 0..4 {
                    line(bottom[i], top[i]);
                }
                for i in 0..4 {
                    line(top[i], top[(i + 1) % 4]);
                }
            }
            Core::Capsule { half_height: h } => {
                hemisphere(t.origin - z * h, x, -z, m, &mut line);
                hemisphere(t.origin + z * h, x, z, m, &mut line);
                sides(&t, m, h, &mut line);
            }
            Core::Cylinder {
                radius,
                half_height,
            } => {
                let r = radius + m;
                let h = half_height + m;
                sides(&t, r, h, &mut line);
                rim(t.origin - z * h, z, x, r, &mut line);
                rim(t.origin + z * h, z, x, r, &mut line);
            }
            Core::Triangle(_)
            | Core::Hull(_)
            | Core::Faces(_)
            | Core::Smooth(_)
            | Core::Path(_) => return None,
        }
        Some(lines)
    }
}
