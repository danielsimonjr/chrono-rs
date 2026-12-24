//! Planar impulse solve for sprocket bearings, wheel bearings, chassis
//! pivots and prismatic idler guides. All links use incoming Jacobians.
use super::{
    super::super::{AxialLoad, M113Components, M113Side},
    Actuation, Bds, Cholesky, M113Chassis, M113Wheel, Quat, Vec3, CHASSIS_COM, CHASSIS_MASS,
    CHASSIS_MOMENTS,
};

/// Trailing arm or idler carriage in SI units. Angle is the world pitch
/// change from nominal orientation, speed the absolute +Y angular rate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M113Carrier {
    pub position: Vec3,
    pub velocity: Vec3,
    pub angle: f64,
    pub speed: f64,
    pub mass: f64,
    pub inertia: f64,
    /// Torque on the arm at the reported pose. Zero on an idler carriage.
    pub spring_torque: f64,
    /// Shock or tensioner at the reported pose. No shocks at stations 2 and 3.
    pub axial: Option<AxialLoad>,
    /// Chassis joint force on the chassis, excluding separate spring loads.
    pub chassis_force: Vec3,
    /// Wheel bearing reaction on this carrier.
    pub wheel_force: Vec3,
}

#[derive(Clone, Copy, Debug)]
struct Mount {
    center: Vec3,
    pivot: Vec3,
    ends: Option<[Vec3; 2]>,
    prismatic: bool,
}

#[derive(Clone, Debug)]
pub(super) struct Suspension {
    pub carriers: [[M113Carrier; 6]; 2],
    mounts: [[Mount; 6]; 2],
}

impl Suspension {
    pub fn new(parts: &M113Components) -> Self {
        let side = |s: &M113Side| {
            let pairs: [_; 6] = std::array::from_fn(|i| {
                let (body, pivot, ends, spring_torque, axial) = if i == 5 {
                    let v = s.idler;
                    (
                        v.carrier,
                        v.carrier_chassis,
                        Some([v.tsda_chassis, v.tsda_carrier]),
                        0.,
                        Some(v.tensioner),
                    )
                } else {
                    let v = s.suspensions[i];
                    (
                        v.arm,
                        v.arm_chassis,
                        v.shock.map(|_| [v.shock_c, v.shock_a]),
                        v.spring_torque,
                        v.shock,
                    )
                };
                let center = body.frame.position;
                (
                    M113Carrier {
                        position: center,
                        velocity: Vec3::ZERO,
                        angle: 0.,
                        speed: 0.,
                        mass: body.mass,
                        inertia: body.inertia[1][1],
                        spring_torque,
                        axial,
                        chassis_force: Vec3::ZERO,
                        wheel_force: Vec3::ZERO,
                    },
                    Mount {
                        center,
                        pivot,
                        ends,
                        prismatic: i == 5,
                    },
                )
            });
            (pairs.map(|p| p.0), pairs.map(|p| p.1))
        };
        let (l, lm) = side(&parts.left);
        let (r, rm) = side(&parts.right);
        Self {
            carriers: [l, r],
            mounts: [lm, rm],
        }
    }
}

// Index 0 is the chassis. Rotors (two gears followed by any wheels)
// precede any carriers. Angles are measured from the initial body axes.
#[derive(Clone, Copy)]
struct Body {
    position: Vec3,
    angle: f64,
    velocity: Vec3,
    speed: f64,
    mass: f64,
    inertia: f64,
}

impl Body {
    fn arm(self, local: Vec3) -> Vec3 {
        Quat::from_axis_angle(Vec3::Y, self.angle).rotate(local)
    }
    fn velocity_at(self, r: Vec3) -> Vec3 {
        self.velocity + Vec3::Y.cross(r) * self.speed
    }
    fn apply(&mut self, impulse: Vec3, angular: f64) {
        self.velocity += impulse / self.mass;
        self.speed += angular / self.inertia;
    }
}

struct Wrench {
    spring: f64,
    axial: Option<AxialLoad>,
    force: Vec3,
    lever_a: Vec3,
    lever_b: Vec3,
}

impl Mount {
    // RSDA acts about +Y on the arm. TSDA applies its axial force to
    // the chassis along the line from the moving end to the chassis end.
    fn wrench(self, chassis: Body, carrier: Body) -> Option<Wrench> {
        let mut load = Wrench {
            spring: if self.prismatic {
                0.
            } else {
                -1e4 - 2.5e4 * (carrier.angle - chassis.angle)
                    - 500. * (carrier.speed - chassis.speed)
            },
            axial: None,
            force: Vec3::ZERO,
            lever_a: Vec3::ZERO,
            lever_b: Vec3::ZERO,
        };
        if let Some([a, b]) = self.ends {
            let ra = chassis.arm(a - CHASSIS_COM);
            let rb = carrier.arm(b - self.center);
            let delta = (chassis.position + ra) - (carrier.position + rb);
            let length = delta.norm();
            if !length.is_normal() {
                return None;
            }
            let dir = delta / length;
            let velocity = dir.dot(chassis.velocity_at(ra) - carrier.velocity_at(rb));
            let force = if self.prismatic {
                2e4 - 1e6 * (length - 0.75) - 1.4e4 * velocity
            } else {
                -100. * velocity
            };
            load.axial = Some(AxialLoad {
                length,
                velocity,
                force,
            });
            load.force = dir * force;
            load.lever_a = ra;
            load.lever_b = rb;
        }
        (load.spring.is_finite() && load.force.is_finite()).then_some(load)
    }
}

#[derive(Clone, Copy)]
struct Row {
    axis: Vec3,
    angular: [f64; 2],
    gap: f64,
}

struct Joint {
    bodies: [usize; 2],
    rows: [Row; 2],
}

impl Joint {
    fn new(bodies: &[Body], indices: [usize; 2], ra: Vec3, rb: Vec3, prismatic: bool) -> Self {
        let [a, b] = indices.map(|i| bodies[i]);
        let gap = (a.position + ra) - (b.position + rb);
        // ChLinkLock differentiates the gap in marker 2's rotating frame.
        // The convective term contributes the gap to its moment arm.
        let translation = |axis: Vec3| Row {
            axis,
            angular: [ra.cross(axis).y, -(rb + gap).cross(axis).y],
            gap: axis.dot(gap),
        };
        let rows = if prismatic {
            // The M113 idler translates along local X. Suppress local Z,
            // and constrain the relative pitch quaternion's Y component.
            [
                translation(b.arm(Vec3::Z)),
                Row {
                    axis: Vec3::ZERO,
                    angular: [1., -1.],
                    gap: 2. * ((a.angle - b.angle) * 0.5).tan(),
                },
            ]
        } else {
            [translation(Vec3::X), translation(Vec3::Z)]
        };
        Self {
            bodies: indices,
            rows,
        }
    }
}

// Solve J M^-1 J^T lambda = -gap/dt - J v_free. Accumulate by body
// because even the fully suspended rig has only 52 joint rows and
// optionally five BDS rows. The two shafts have angular inertia only.
fn project_rows(
    dt: f64,
    bodies: &mut Vec<Body>,
    joints: &[Joint],
    bds: Option<&mut Bds>,
) -> Option<Vec<Vec3>> {
    let n = bodies.len();
    let base = joints.len() * 2;
    let mut rows = base;
    if let Some(d) = bds.as_deref() {
        rows += 5;
        let shaft = |speed: f64, inertia: f64| Body {
            speed,
            inertia,
            angle: 0.,
            velocity: Vec3::ZERO,
            position: Vec3::ZERO,
            mass: 1., // No translational Jacobian entries for a shaft.
        };
        bodies.push(shaft(d.state.drive_speed, 0.5));
        bodies.push(shaft(d.state.box_speed, 0.6));
    }
    let mut gram = vec![0.; rows * rows];
    let mut rhs = vec![0.; rows];
    let mut blocks = vec![Vec::new(); bodies.len()];
    for (j, joint) in joints.iter().enumerate() {
        let [a, b] = joint.bodies;
        for (d, row) in joint.rows.iter().enumerate() {
            let i = 2 * j + d;
            rhs[i] = -row.gap / dt;
            blocks[a].push((i, row.axis, row.angular[0]));
            blocks[b].push((i, -row.axis, row.angular[1]));
        }
    }
    if let Some(d) = bds.as_deref() {
        for (k, row) in d.rows(dt, bodies[0].angle).into_iter().enumerate() {
            let i = base + k;
            rhs[i] = row.target;
            gram[rows * i + i] = row.compliance;
            for (index, c) in [0, 1, 2, n, n + 1].into_iter().zip(row.coefficients) {
                if c != 0. {
                    blocks[index].push((i, Vec3::ZERO, c));
                }
            }
        }
    }
    for (body, block) in bodies.iter().zip(&blocks) {
        for &(i, axis, spin) in block {
            rhs[i] -= axis.dot(body.velocity) + spin * body.speed;
            for &(j, other, angular) in block {
                gram[rows * i + j] += axis.dot(other) / body.mass + spin * angular / body.inertia;
            }
        }
    }
    let impulses = Cholesky::new(&gram).ok()?.solve(&rhs).ok()?;
    for (body, block) in bodies.iter_mut().zip(blocks) {
        for (i, axis, spin) in block {
            body.apply(axis * impulses[i], spin * impulses[i]);
        }
        body.position += body.velocity * dt;
        body.angle += body.speed * dt;
        if !body.position.is_finite() || !body.angle.is_finite() {
            return None;
        }
    }
    if let Some(d) = bds {
        d.finish(
            dt,
            [1, 2, n, n + 1].map(|i| bodies[i].speed),
            &impulses[base..],
        )?;
    }
    joints
        .iter()
        .zip(impulses[..base].as_chunks::<2>().0)
        .map(|(j, p)| {
            // GetReaction1 rotates the multiplier by the updated marker 2 pose.
            let turn = bodies[j.bodies[1]].speed * dt;
            let impulse = j.rows[0].axis * p[0] + j.rows[1].axis * p[1];
            let force = Quat::from_axis_angle(Vec3::Y, turn).rotate(impulse / dt);
            force.is_finite().then_some(force)
        })
        .collect()
}

pub(super) fn project(
    dt: f64,
    gravity: Vec3,
    actuation: Actuation<'_>,
    chassis: &mut M113Chassis,
    rotors: &mut [M113Wheel],
    suspension: Option<&mut Suspension>,
) -> Option<()> {
    let mut bodies = vec![Body {
        position: chassis.position,
        angle: chassis.pitch,
        velocity: chassis.velocity + gravity * dt,
        speed: chassis.speed,
        mass: CHASSIS_MASS,
        inertia: CHASSIS_MOMENTS.y,
    }];
    if matches!(actuation, Actuation::Shafts(_)) {
        // Two 0.4 kg m² brake shafts constrained to the chassis pitch rate.
        bodies[0].inertia += 2. * 0.4;
    }
    // Rotor angular velocities already include contact and shaft loads.
    // The bearing acts through the center, so its initial angle drops out.
    for r in rotors.iter() {
        bodies.push(Body {
            position: r.position,
            angle: 0.,
            velocity: r.velocity + (gravity + r.contact_force / r.mass) * dt,
            speed: r.speed,
            mass: r.mass,
            inertia: r.inertia,
        });
    }
    let start = bodies.len();
    let mut joints = Vec::new();
    let mut pivots = Vec::new();
    if let Some(s) = suspension.as_deref() {
        for c in s.carriers.as_flattened() {
            bodies.push(Body {
                position: c.position,
                angle: c.angle,
                velocity: c.velocity + gravity * dt,
                speed: c.speed,
                mass: c.mass,
                inertia: c.inertia,
            });
        }
        // Evaluate every spring and shock at the same incoming motion.
        // Gravity appears in both endpoint velocities and cancels.
        let base = bodies[0];
        for (i, m) in s.mounts.as_flattened().iter().enumerate() {
            let k = start + i;
            let body = bodies[k];
            let w = m.wrench(base, body)?;
            let p = w.force * dt;
            bodies[0].apply(p, w.lever_a.cross(p).y - w.spring * dt);
            bodies[k].apply(-p, w.spring * dt - w.lever_b.cross(p).y);
            pivots.push(Joint::new(
                &bodies,
                [0, k],
                base.arm(m.pivot - CHASSIS_COM),
                body.arm(m.pivot - m.center),
                m.prismatic,
            ));
        }
    }
    for (i, r) in rotors.iter().enumerate() {
        let (parent, origin) = if let Some(s) = suspension.as_deref().filter(|_| i >= 2) {
            (start + i - 2, s.mounts.as_flattened()[i - 2].center)
        } else {
            (0, CHASSIS_COM)
        };
        let arm = bodies[parent].arm(r.mount - origin);
        joints.push(Joint::new(&bodies, [parent, 1 + i], arm, Vec3::ZERO, false));
    }
    let bds = match actuation {
        Actuation::Direct(brake) => {
            bodies[0].apply(Vec3::ZERO, brake * dt);
            None
        }
        Actuation::Shafts(d) => {
            for (body, torque) in bodies.iter_mut().zip(d.slip_loads()) {
                body.apply(Vec3::ZERO, torque * dt);
            }
            Some(d)
        }
    };
    joints.extend(pivots);
    let reactions = project_rows(dt, &mut bodies, &joints, bds)?;
    chassis.velocity = bodies[0].velocity;
    chassis.speed = bodies[0].speed;
    chassis.position = bodies[0].position;
    chassis.pitch = bodies[0].angle;
    for (i, r) in rotors.iter_mut().enumerate() {
        let body = bodies[1 + i];
        r.velocity = body.velocity;
        r.position = body.position;
        r.angle += (body.speed - r.speed) * dt;
        r.speed = body.speed;
        r.chassis_force = if i >= 2 && suspension.is_some() {
            Vec3::ZERO
        } else {
            reactions[i]
        };
        if !r.angle.is_finite() {
            return None;
        }
    }
    if let Some(s) = suspension {
        for (i, c) in s.carriers.as_flattened_mut().iter_mut().enumerate() {
            let body = bodies[start + i];
            let w = s.mounts.as_flattened()[i].wrench(bodies[0], body)?;
            c.position = body.position;
            c.angle = body.angle;
            c.velocity = body.velocity;
            c.speed = body.speed;
            c.spring_torque = w.spring;
            c.axial = w.axial;
            c.wheel_force = reactions[2 + i];
            c.chassis_force = reactions[rotors.len() + i];
        }
    }
    Some(())
}
