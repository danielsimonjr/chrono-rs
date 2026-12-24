//! Persistent loads tied to a guide joint, a linear motor or a body mesh. All
//! are evaluated once per step, from the state at its start.
//!
//! * [LinkLoad::Slide] is the `ForceZ` (ChLinkForce) and `LimitZ` cushion
//!   (ChLinkLimit) of a `ChLinkLockPrismatic`. The coordinate is the slider
//!   marker travel along the guide axis in metres. Hard stops belong to the
//!   joint; see `System::set_prismatic_limits`. The force acts at the slider
//!   marker with equal and opposite forces, as `ChLinkMarkers::IntLoadResidual_F`.
//! * [LinkLoad::MotorForce] is `ChLinkMotorLinearForce`: a force of
//!   `modulation(t)` newtons along the guide axis. The guide joint is separate.
//! * [LinkLoad::Mesh] is `ChLoadBodyMesh`: a triangle mesh fixed to a body,
//!   with one absolute force per loaded vertex.
//!
//! The C++ call `Initialize(slider, guide, frame)` maps to the guide as joint body A and the slider as body B.

use super::Modulation;
use crate::{
    archive::{Reader, Writer},
    joints::Joint,
    links::{LinkForce, LinkLimit},
    math::Vec3,
    physics::Body,
};

// A system holds a handful of these loads, so boxing the largest variant would only add indirection.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum LinkLoad {
    /// Spring-damper-actuator and cushion on the travel of a prismatic joint.
    Slide {
        /// Index of the `Joint::Prismatic` or `Joint::LimitedPrismatic`.
        joint: usize,
        force: LinkForce,
        limit: LinkLimit,
    },
    /// Axial force of a linear motor.
    MotorForce {
        guide: usize,
        slider: usize,
        /// Unit axis in the guide frame.
        axis: Vec3,
        /// Application point in the slider frame, in metres.
        point: Vec3,
        /// Force in newtons as a function of time in seconds.
        modulation: Modulation,
    },
    /// Mesh fixed to a body. `forces` holds (vertex, absolute force in N) pairs.
    Mesh {
        body: usize,
        /// Vertices in the body frame, in metres.
        vertices: Vec<Vec3>,
        triangles: Vec<[usize; 3]>,
        forces: Vec<(usize, Vec3)>,
    },
}

fn slide(joint: &Joint) -> Option<(usize, usize, Vec3, Vec3, Vec3)> {
    match *joint {
        Joint::Prismatic {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            ..
        }
        | Joint::LimitedPrismatic {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            ..
        } => Some((a, b, local_a, local_b, axis_a)),
        _ => None,
    }
}

fn usable(bodies: &[Body], id: usize) -> bool {
    bodies
        .get(id)
        .is_some_and(|b| b.position.is_finite() && b.orientation.norm().is_normal())
}

fn pair(bodies: &[Body], guide: usize, slider: usize) -> Option<()> {
    (guide != slider
        && usable(bodies, guide)
        && usable(bodies, slider)
        && !(bodies[guide].fixed && bodies[slider].fixed))
        .then_some(())
}

fn point_velocity(body: &Body, point: Vec3) -> Vec3 {
    if body.fixed {
        Vec3::ZERO
    } else {
        body.velocity + body.angular_velocity.cross(point - body.position)
    }
}

impl LinkLoad {
    /// Check body references, the guide joint and every stored number.
    /// The joint that the load reads.
    pub(crate) fn joint(&self) -> Option<usize> {
        match self {
            Self::Slide { joint, .. } => Some(*joint),
            _ => None,
        }
    }

    /// Whether the load acts on this body.
    pub(crate) fn uses_body(&self, id: usize, joints: &[Joint]) -> bool {
        match self {
            Self::Slide { joint, .. } => {
                joints.get(*joint).is_some_and(|j| j.bodies().contains(&id))
            }
            Self::MotorForce { guide, slider, .. } => [*guide, *slider].contains(&id),
            Self::Mesh { body, .. } => *body == id,
        }
    }

    pub fn valid(&self, joints: &[Joint], bodies: &[Body]) -> bool {
        match self {
            Self::Slide { joint, .. } => {
                joints
                    .get(*joint)
                    .and_then(slide)
                    .is_some_and(|(a, b, la, lb, axis)| {
                        pair(bodies, a, b).is_some()
                            && la.is_finite()
                            && lb.is_finite()
                            && axis.norm().is_normal()
                    })
            }
            Self::MotorForce {
                guide,
                slider,
                axis,
                point,
                modulation,
            } => {
                pair(bodies, *guide, *slider).is_some()
                    && point.is_finite()
                    && axis.is_finite()
                    && (axis.norm() - 1.).abs() <= 1e-10
                    && modulation.value(0.).is_some()
            }
            Self::Mesh {
                body,
                vertices,
                triangles,
                forces,
            } => {
                usable(bodies, *body)
                    && vertices.iter().all(|v| v.is_finite())
                    && triangles.iter().flatten().all(|&i| i < vertices.len())
                    && forces
                        .iter()
                        .all(|(i, f)| *i < vertices.len() && f.is_finite())
            }
        }
    }

    /// Add the load to the bodies for a step that starts at `time` seconds.
    pub(crate) fn apply(&self, joints: &[Joint], bodies: &mut [Body], time: f64) -> Option<()> {
        let (guide, slider, axis, point, total) = match self {
            Self::Slide {
                joint,
                force,
                limit,
            } => {
                let (a, b, local_a, local_b, axis_a) = slide(joints.get(*joint)?)?;
                pair(bodies, a, b)?;
                let axis = bodies[a].direction_to_world(axis_a.normalized());
                let p2 = bodies[a].point_to_world(local_a);
                let p1 = bodies[b].point_to_world(local_b);
                let d = p1 - p2;
                let spin = if bodies[a].fixed {
                    Vec3::ZERO
                } else {
                    bodies[a].angular_velocity
                };
                // Rate of the coordinate in the rotating guide marker frame.
                let rate = axis.dot(
                    point_velocity(&bodies[b], p1) - point_velocity(&bodies[a], p2) - spin.cross(d),
                );
                let x = axis.dot(d);
                let mut total = force.force_torque(x, rate, time)?;
                if limit.is_active() {
                    total += limit.force_torque(x, rate)?;
                }
                (a, b, axis, p1, total)
            }
            Self::MotorForce {
                guide,
                slider,
                axis,
                point,
                modulation,
            } => {
                pair(bodies, *guide, *slider)?;
                let axis = bodies[*guide].direction_to_world(*axis);
                let p1 = bodies[*slider].point_to_world(*point);
                (*guide, *slider, axis, p1, modulation.value(time)?)
            }
            Self::Mesh {
                body,
                vertices,
                forces,
                ..
            } => {
                if !usable(bodies, *body) {
                    return None;
                }
                for &(i, force) in forces {
                    let at = bodies[*body].point_to_world(*vertices.get(i)?);
                    if !bodies[*body].fixed {
                        bodies[*body].apply_force_at(force, at);
                    }
                }
                return Some(());
            }
        };
        let load = axis * total;
        if !load.is_finite() {
            return None;
        }
        if !bodies[slider].fixed {
            bodies[slider].apply_force_at(load, point);
        }
        if !bodies[guide].fixed {
            bodies[guide].apply_force_at(-load, point);
        }
        Some(())
    }

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        match self {
            Self::Slide {
                joint,
                force,
                limit,
            } => {
                w.u8(0)?;
                w.usize(*joint)?;
                force.write(w)?;
                limit.write(w)
            }
            Self::MotorForce {
                guide,
                slider,
                axis,
                point,
                modulation,
            } => {
                w.u8(1)?;
                w.usize(*guide)?;
                w.usize(*slider)?;
                w.vec3(*axis)?;
                w.vec3(*point)?;
                modulation.write(w)
            }
            Self::Mesh {
                body,
                vertices,
                triangles,
                forces,
            } => {
                w.u8(2)?;
                w.usize(*body)?;
                w.usize(vertices.len())?;
                for v in vertices {
                    w.vec3(*v)?;
                }
                w.usize(triangles.len())?;
                for t in triangles {
                    for &i in t {
                        w.usize(i)?;
                    }
                }
                w.usize(forces.len())?;
                for &(i, f) in forces {
                    w.usize(i)?;
                    w.vec3(f)?;
                }
                Some(())
            }
        }
    }

    pub(crate) fn read(r: &mut Reader<'_>, joints: &[Joint], bodies: &[Body]) -> Option<Self> {
        let load = match r.u8()? {
            0 => Self::Slide {
                joint: r.usize()?,
                force: LinkForce::read(r)?,
                limit: LinkLimit::read(r)?,
            },
            1 => Self::MotorForce {
                guide: r.usize()?,
                slider: r.usize()?,
                axis: r.vec3()?,
                point: r.vec3()?,
                modulation: Modulation::read(r)?,
            },
            2 => {
                let body = r.usize()?;
                let mut vertices = Vec::new();
                for _ in 0..r.count(24)? {
                    vertices.push(r.vec3()?);
                }
                let mut triangles = Vec::new();
                for _ in 0..r.count(12)? {
                    triangles.push([r.usize()?, r.usize()?, r.usize()?]);
                }
                let mut forces = Vec::new();
                for _ in 0..r.count(28)? {
                    forces.push((r.usize()?, r.vec3()?));
                }
                Self::Mesh {
                    body,
                    vertices,
                    triangles,
                    forces,
                }
            }
            _ => return None,
        };
        load.valid(joints, bodies).then_some(load)
    }

    // The smallest record is an empty mesh: tag, body and three counts.
    pub(crate) const MIN_BYTES: usize = 1 + 4 + 3 * 4;
}
