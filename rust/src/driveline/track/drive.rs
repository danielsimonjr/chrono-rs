//! M113 single-pin drive on a fixed or planar chassis. Optional road
//! wheels and idlers. No bending springs. External loads must retain reflection symmetry
//! about the shoe center plane, leaving three degrees of freedom per shoe.
use super::{
    components::{GEAR_MASS, GEAR_MOMENTS, SHOE_MASS, SHOE_MOMENTS},
    m113_sprocket_contacts, SinglePinSpec,
};
use crate::{
    dense::Cholesky,
    geometry::Contact,
    math::{Frame, Quat, Vec3},
    physics::{
        smc::{surface_force, Surface},
        HertzMaterial, Material, Smc,
    },
};

mod pair;
pub use pair::{
    M113Bds, M113BdsControls, M113Carrier, M113Chassis, M113Clutch, M113Controls, M113Drive,
    M113Driver, M113Powertrain, M113TrackPair, M113Wheel, M113WheelMounts,
};

const INERTIA: f64 = SHOE_MOMENTS.y;
const HALF_PITCH: f64 = 0.077;

// Shaft inertia of 0.4 kg m² reflected through the coaxial constraint.
const GEAR_INERTIA: f64 = GEAR_MOMENTS.y + 0.4;

/// One external terrain load, following Chrono Vehicle's TerrainForce.
/// All vectors are world coordinates. Use a zero load for an unsupported shoe.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ShoeLoad {
    /// Force application point in metres on the chain center plane.
    pub point: Vec3,
    /// Force on the shoe in N (X and Z components).
    pub force: Vec3,
    /// Additional torque in N m (Y component).
    pub moment: Vec3,
}

impl ShoeLoad {
    fn torque(self, center: Vec3) -> Option<f64> {
        if !self.point.is_finite()
            || !self.force.is_finite()
            || !self.moment.is_finite()
            || self.force.y != 0.
            || self.moment.x != 0.
            || self.moment.z != 0.
            || (self.force != Vec3::ZERO && (self.point.y - center.y).abs() > 1e-12)
        {
            return None;
        }
        let torque = self.moment.y + (self.point - center).cross(self.force).y;
        torque.is_finite().then_some(torque)
    }
}

/// Horizontal test belt at the start of one step. Its footprint is fixed in
/// X and unbounded along Y. The caller advances the height for vertical travel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackBelt {
    /// Inclusive world X bounds in metres, increasing order.
    pub span: [f64; 2],
    pub height: f64,
    /// Surface velocity in m/s, with zero lateral component.
    pub velocity: Vec3,
    pub friction: f64,
}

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
    /// Revolute joint reaction on the chassis in world coordinates, N.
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
        let spec = SinglePinSpec::m113(left)?;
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
        self.integrate(dt, shaft_load, Vec3::ZERO, None)
    }

    /// Sample the four lower corners of each M113 single-pin pad against a
    /// moving belt. Evaluate Chrono's default Hertz law independently at each
    /// penetrating corner. Both surfaces use the pad's 10 MPa stiffness and
    /// 0.75 restitution, with 1 kg belt contact mass and 0.1 m contact radius.
    /// Return the resultant at each pad's bottom center for [Self::step_loaded].
    /// This is an external terrain model, independent of the sprocket contacts.
    pub fn belt_loads(&self, dt: f64, belt: TrackBelt) -> Option<Vec<ShoeLoad>> {
        let [start, end] = belt.span;
        if !dt.is_finite()
            || dt <= 0.
            || !start.is_finite()
            || !end.is_finite()
            || start >= end
            || !belt.height.is_finite()
            || !belt.velocity.is_finite()
            || belt.velocity.y != 0.
            || !(belt.friction as f32).is_finite()
            || belt.friction < 0.
        {
            return None;
        }
        let mut support = surface(1., belt.friction);
        let mut pad = surface(SHOE_MASS, 0.8);
        support.hertz_material.young = 1e7;
        pad.hertz_material.young = 1e7;
        let mut loads = Vec::with_capacity(self.state.shoes.len());
        for shoe in &self.state.shoes {
            let mut load = ShoeLoad {
                point: shoe.frame.transform_point(-0.03 * Vec3::Z),
                ..ShoeLoad::default()
            };
            // M113_TrackShoeSinglePin.cpp box_bottom, center Z = -0.015 m.
            for x in [-0.055, 0.055] {
                for y in [-0.095, 0.095] {
                    let p = shoe.frame.transform_point(Vec3::new(x, y, -0.03));
                    if p.x < start || p.x > end || p.z >= belt.height {
                        continue;
                    }
                    let c = Contact {
                        point_a: Vec3::new(p.x, p.y, belt.height),
                        point_b: p,
                        normal: Vec3::Z,
                        depth: p.z - belt.height,
                        effective_radius: 0.1,
                    };
                    let v = shoe.velocity + Vec3::Y.cross(p - shoe.frame.position) * shoe.speed;
                    let force =
                        surface_force(Smc::default(), &support, &pad, c, v - belt.velocity, dt)?;
                    load.force += force;
                    // Equal left/right corner loads cancel roll and yaw.
                    load.moment.y += (p - load.point).cross(force).y;
                }
            }
            load.torque(shoe.frame.position)?;
            loads.push(load);
        }
        Some(loads)
    }

    /// Advance with world-space gravity and one external load per shoe, in
    /// assembly order. Like ChTrackAssembly::Synchronize, replace all terrain
    /// loads on every call. [ShoeState::contact_force] counts sprocket contact
    /// only. [TrackState::chassis_force] also includes the gear's weight.
    pub fn step_loaded(
        &mut self,
        dt: f64,
        shaft_load: f64,
        gravity: Vec3,
        loads: &[ShoeLoad],
    ) -> Option<&TrackState> {
        self.integrate(dt, shaft_load, gravity, Some(loads))
    }

    fn integrate(
        &mut self,
        dt: f64,
        shaft_load: f64,
        gravity: Vec3,
        loads: Option<&[ShoeLoad]>,
    ) -> Option<&TrackState> {
        self.state = self.advance(dt, shaft_load, gravity, loads, Vec3::ZERO)?;
        Some(&self.state)
    }

    // Both rigs solve the pin rows independently of the bearings. SMC uses
    // incoming motion for the gear and shoe velocities at each witness.
    fn advance(
        &self,
        dt: f64,
        shaft_load: f64,
        gravity: Vec3,
        loads: Option<&[ShoeLoad]>,
        gear_velocity: Vec3,
    ) -> Option<TrackState> {
        let state = &self.state;
        if !gravity.is_finite()
            || gravity.y != 0.
            || loads.is_some_and(|v| v.len() != state.shoes.len())
        {
            return None;
        }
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
        for (id, shoe) in shoes.iter_mut().enumerate() {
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
                    - Vec3::Y.cross(r_a) * state.speed
                    - gear_velocity;
                let force = surface_force(Smc::default(), &a, &b, c, relative, dt)?;
                contacts += 1;
                gear_force -= force;
                gear_torque -= r_a.cross(force).y;
                shoe.contact_force += force;
                torque += r_b.cross(force).y;
            }
            let external = loads.map(|values| values[id]).unwrap_or_default();
            torque += external.torque(shoe.frame.position)?;
            let force = shoe.contact_force + external.force + gravity * SHOE_MASS;
            shoe.velocity += force * (dt / SHOE_MASS);
            shoe.speed += torque * dt / INERTIA;
        }
        // Eliminate the shaft-body equality: the shaft spins about -Y.
        let speed = state.speed + (gear_torque - shaft_load) * dt / GEAR_INERTIA;
        let angle = state.angle + speed * dt;
        if !angle.is_finite() || !gear_force.is_finite() {
            return None;
        }
        // GetReaction1 transforms the multiplier on marker 2 with the advanced
        // gear orientation. The actual pre-step tooth load remains gear_force.
        let chassis_force =
            Quat::from_axis_angle(Vec3::Y, speed * dt).rotate(gear_force + gravity * GEAR_MASS);
        if !chassis_force.is_finite() {
            return None;
        }
        project(&mut shoes, dt)?;
        Some(TrackState {
            time,
            angle,
            speed,
            shaft_speed: -speed,
            contacts,
            gear_force,
            gear_torque,
            chassis_force,
            shoes,
        })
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
        shoe.tension = crate::math::hypot(impulses[2 * i], impulses[2 * i + 1]) / dt;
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
