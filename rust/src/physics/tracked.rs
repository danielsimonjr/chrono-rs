//! ChTimestepperEulerImplicitLinearized builds the rigid residual in assembly
//! order. This path is private to the rigid single-pin co-simulation world.
//! Gaps this small matter to the projected BB solver when contacts change.
use super::{Body, Item, System, Vec3};
use crate::{joints::contact::local_spin, mbd_matrix::Matrix33};

fn basis(body: &Body) -> Option<Matrix33> {
    body.assigned_basis()
        .or_else(|| Matrix33::from_raw_quaternion(body.orientation))
}

impl System {
    /// M v + dt F. Add each element separately before multiplying by M^-1.
    pub(super) fn tracked_momentum(&self, dt: f64) -> Option<Vec<f64>> {
        let mut r = vec![0.; 6 * self.bodies.len()];
        let add = |dst: &mut [f64], id: usize, f: Vec3, t: Vec3| {
            for (v, x) in dst[6 * id..].iter_mut().zip([f.x, f.y, f.z, t.x, t.y, t.z]) {
                *v += x * dt;
            }
        };
        for (i, b) in self.bodies.iter().enumerate() {
            let w = local_spin(b, b.angular_velocity);
            let torque = if b.use_gyro_torque {
                -b.gyro(w)
            } else {
                Vec3::ZERO
            };
            add(&mut r, i, self.gravity * b.mass, torque);
        }
        // Suspension springs and torsion bars are interleaved on each side.
        for item in self.links() {
            match item {
                Item::Torsion(k) => {
                    for (i, f, t) in self.torsion[k].loads(&self.bodies)? {
                        add(&mut r, i, f, basis(&self.bodies[i])?.transpose() * t);
                    }
                }
                Item::Spring(k) => {
                    let spring = &self.springs[k];
                    let g = &spring.geometry;
                    let (st, [pa, pb], axis) = spring.evaluate(
                        &self.bodies,
                        &self.bodies,
                        [self.bodies[g.a].orientation, self.bodies[g.b].orientation],
                        self.time,
                        true,
                    );
                    let v = axis * st.force;
                    for (i, p, f) in [(g.a, pa, -v), (g.b, pb, v)] {
                        let b = &self.bodies[i];
                        add(
                            &mut r,
                            i,
                            f,
                            basis(b)?.transpose() * (p - b.position).cross(f),
                        );
                    }
                }
                _ => (),
            }
        }
        // The tracked node installs separate loads for each force and moment.
        // A delayed terrain force keeps its world point. Chassis loads use
        // the current body frame.
        for l in &self.loads {
            if l.reaction.is_some() || l.compiled_frame.is_some() {
                return None;
            }
            let i = l.body;
            let b = &self.bodies[i];
            let rotation = basis(b)?;
            let direction = if l.local {
                rotation * l.vector
            } else {
                l.vector
            };
            let v = direction * l.modulation.value(self.time)?;
            let (f, t) = if let Some(p) = l.point {
                let p = if l.point_local {
                    b.position + rotation * p
                } else {
                    p
                };
                (v, (p - b.position).cross(v))
            } else {
                (Vec3::ZERO, v)
            };
            add(&mut r, i, f, rotation.transpose() * t);
        }
        for (i, b) in self.bodies.iter().enumerate() {
            for slot in &b.accumulators {
                add(&mut r, i, slot.force, slot.torque);
            }
        }
        for (hit, reaction) in self.hits.iter().zip(&self.trial_contact_reactions) {
            for (id, point, sign) in [
                (hit.a, hit.contact.point_a, -dt),
                (hit.b, hit.contact.point_b, dt),
            ] {
                if self.bodies[id].is_active() {
                    self.contactable(id)?
                        .load_residual_f(reaction.force * sign, Vec3::ZERO, point, &mut r)
                        .ok()?;
                }
            }
        }
        for (i, b) in self.bodies.iter().enumerate() {
            let w = local_spin(b, b.angular_velocity);
            let v = b.velocity;
            let j = b.inertia;
            for (dst, x) in r[i * 6..].iter_mut().zip([
                b.mass * v.x,
                b.mass * v.y,
                b.mass * v.z,
                j.x * w.x,
                j.y * w.y,
                j.z * w.z,
            ]) {
                *dst += x;
            }
        }
        Some(r)
    }
}
