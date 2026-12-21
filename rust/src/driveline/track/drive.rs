//! M113 single-pin drive on a fixed chassis. Free chain, no ground,
//! suspension, guide wheels, bending springs or gravity. Reflection symmetry
//! about the shoe center plane leaves three degrees of freedom per shoe.
use super::{
    components::{GEAR_MASS, GEAR_MOMENTS, SHOE_MASS, SHOE_MOMENTS},
    m113_sprocket_contacts, SinglePinSpec,
};
use crate::{
    dense::Cholesky,
    math::{Frame, Quat, Vec3},
    physics::{
        smc::{surface_force, Surface},
        HertzMaterial, Material, Smc,
    },
};

const INERTIA: f64 = SHOE_MOMENTS.y;
const HALF_PITCH: f64 = 0.077;

const SHAFT_INERTIA: f64 = 0.4;

/// Position and rates after the step, with the loads used for that step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShoeState {
    pub frame: Frame,
    pub velocity: Vec3,
    /// Angular speed about +Y, rad/s.
    pub speed: f64,
    /// Total sprocket load on this shoe, world coordinates, N.
    pub contact_force: Vec3,
    /// Magnitude of ChTrackShoeSinglePin::GetTension at the outgoing pin, N.
    pub tension: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TrackState {
    pub time: f64,
    /// Sprocket angle and speed about +Y, radians and rad/s.
    pub angle: f64,
    pub speed: f64,
    /// Axle speed about its -Y axis, rad/s.
    pub shaft_speed: f64,
    /// Number of penetrating tooth witnesses across the two gear planes.
    pub contacts: usize,
    /// Net contact force on the gear (world N) and moment about its axis (N m).
    pub gear_force: Vec3,
    pub gear_torque: f64,
    /// Revolute joint reaction on the fixed chassis in world coordinates, N.
    pub chassis_force: Vec3,
    pub shoes: Vec<ShoeState>,
}

/// One closed loop and its gear and axle. Instantiate each side separately.
#[derive(Clone, Debug)]
pub struct M113Track {
    mount: Vec3,
    state: TrackState,
}

fn surface(mass: f64, friction: f64) -> Surface {
    Surface {
        mass,
        material: Material {
            friction: Some(friction),
            restitution: Some(0.75),
            ..Default::default()
        },
        hertz_material: HertzMaterial {
            young: 1e9,
            poisson: 0.3,
        },
        smc_material: Default::default(),
    }
}

impl M113Track {
    /// Stationary chain, gear at `angle` radians spinning at `speed` rad/s about +Y.
    pub fn new(left: bool, angle: f64, speed: f64) -> Option<Self> {
        if !angle.is_finite() || !speed.is_finite() {
            return None;
        }
        let spec = SinglePinSpec::m113(left);
        let assembly = spec.assemble()?;
        if !assembly.ccw || assembly.closure_error() > 1e-10 {
            return None;
        }
        let shoes = assembly
            .shoes
            .into_iter()
            .map(|frame| ShoeState {
                frame,
                velocity: Vec3::ZERO,
                speed: 0.,
                contact_force: Vec3::ZERO,
                tension: 0.,
            })
            .collect();
        Some(Self {
            mount: spec.sprocket,
            state: TrackState {
                time: 0.,
                angle,
                speed,
                shaft_speed: -speed,
                contacts: 0,
                gear_force: Vec3::ZERO,
                gear_torque: 0.,
                chassis_force: Vec3::ZERO,
                shoes,
            },
        })
    }

    pub fn state(&self) -> &TrackState {
        &self.state
    }

    /// Advance by `dt` seconds. Positive shaft load (N m) brakes a gear turning
    /// about +Y and continues to drive it backwards after zero speed.
    /// Failed steps leave poses, velocities and the previous reports intact.
    pub fn step(&mut self, dt: f64, shaft_load: f64) -> Option<&TrackState> {
        let state = &self.state;
        let time = state.time + dt;
        if !time.is_finite() || time <= state.time || !shaft_load.is_finite() {
            return None;
        }
        let gear = Frame::new(self.mount, Quat::from_axis_angle(Vec3::Y, state.angle));
        let a = surface(GEAR_MASS, 0.4);
        let b = surface(SHOE_MASS, 0.8);
        let mut gear_force = Vec3::ZERO;
        let mut gear_torque = 0.;
        let mut contacts = 0;
        let mut shoes = state.shoes.clone();
        for shoe in &mut shoes {
            shoe.contact_force = Vec3::ZERO;
            let mut torque = 0.;
            for hit in m113_sprocket_contacts(gear, shoe.frame, false)? {
                let c = hit.contact;
                if c.depth >= 0. {
                    continue;
                }
                let r_a = c.point_a - self.mount;
                let r_b = c.point_b - shoe.frame.position;
                let relative = shoe.velocity + Vec3::Y.cross(r_b) * shoe.speed
                    - Vec3::Y.cross(r_a) * state.speed;
                let force = surface_force(Smc::default(), &a, &b, c, relative, dt)?;
                contacts += 1;
                gear_force -= force;
                gear_torque -= r_a.cross(force).y;
                shoe.contact_force += force;
                torque += r_b.cross(force).y;
            }
            shoe.velocity += shoe.contact_force * (dt / SHOE_MASS);
            shoe.speed += torque * dt / INERTIA;
        }
        // Eliminate the shaft-body equality: the shaft spins about -Y.
        let speed =
            state.speed + (gear_torque - shaft_load) * dt / (GEAR_MOMENTS.y + SHAFT_INERTIA);
        let angle = state.angle + speed * dt;
        if !angle.is_finite() || !gear_force.is_finite() {
            return None;
        }
        // GetReaction1 transforms the multiplier on marker 2 with the advanced
        // gear orientation. The actual pre-step tooth load remains gear_force.
        let chassis_force = Quat::from_axis_angle(Vec3::Y, speed * dt).rotate(gear_force);
        if !chassis_force.is_finite() {
            return None;
        }
        project(&mut shoes, dt)?;
        self.state = TrackState {
            time,
            angle,
            speed,
            shaft_speed: -speed,
            contacts,
            gear_force,
            gear_torque,
            chassis_force,
            shoes,
        };
        Some(&self.state)
    }
}

// Solve J M^-1 J^T lambda = -gap/dt - J v_free for all pins simultaneously.
// Each body contributes to two coordinates of its incoming and outgoing pins.
fn project(shoes: &mut [ShoeState], dt: f64) -> Option<()> {
    let n = shoes.len();
    let rows = 2 * n;
    let mut gram = vec![0.; rows * rows];
    let mut rhs = vec![0.; rows];
    let mut blocks = Vec::with_capacity(n);
    for (i, shoe) in shoes.iter().enumerate() {
        let next = &shoes[(i + 1) % n];
        let arm = shoe.frame.rotation.rotate(Vec3::X * HALF_PITCH);
        let gap = next.frame.transform_point(-Vec3::X * HALF_PITCH) - (shoe.frame.position + arm);
        rhs[2 * i] = -gap.x / dt;
        rhs[2 * i + 1] = -gap.z / dt;
        // ChLinkLock differentiates the position gap in the outgoing
        // shoe's rotating marker frame. Pin 1 uses ChLinkUniversal, which
        // measures it in fixed axes and has no convective term.
        let outgoing = if i == 1 { arm } else { arm + gap };
        let previous = 2 * ((i + n - 1) % n);
        blocks.push([
            (previous, Vec3::X, -arm.z),
            (previous + 1, Vec3::Z, arm.x),
            (2 * i, -Vec3::X, -outgoing.z),
            (2 * i + 1, -Vec3::Z, outgoing.x),
        ]);
    }
    for (block, shoe) in blocks.iter().zip(shoes.iter()) {
        for &(i, axis, spin) in block {
            rhs[i] -= axis.dot(shoe.velocity) + spin * shoe.speed;
            for &(j, other, angular) in block {
                gram[i * rows + j] += axis.dot(other) / SHOE_MASS + spin * angular / INERTIA;
            }
        }
    }
    let impulses = Cholesky::new(&gram).ok()?.solve(&rhs).ok()?;
    for (i, (block, shoe)) in blocks.iter().zip(shoes).enumerate() {
        for &(j, axis, spin) in block {
            shoe.velocity += axis * (impulses[j] / SHOE_MASS);
            shoe.speed += spin * impulses[j] / INERTIA;
        }
        shoe.tension = impulses[2 * i].hypot(impulses[2 * i + 1]) / dt;
        let position = shoe.frame.position + shoe.velocity * dt;
        let angle = shoe.speed * dt;
        if !position.is_finite() || !angle.is_finite() || !shoe.tension.is_finite() {
            return None;
        }
        shoe.frame = Frame::new(
            position,
            shoe.frame.rotation * Quat::from_axis_angle(Vec3::Y, angle),
        );
    }
    Some(())
}
