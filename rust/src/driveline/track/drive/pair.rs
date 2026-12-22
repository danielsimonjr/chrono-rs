//! Left and right M113 chains linked through two revolute bearings to one
//! chassis. Chassis coordinates are the center of mass and pitch about +Y.
//! The planar guide absorbs lateral loads and roll/yaw moments.
use super::{
    super::components::{CHASSIS_COM, CHASSIS_MASS, CHASSIS_MOMENTS},
    Cholesky, M113Track, Quat, ShoeLoad, TrackBelt, TrackState, Vec3, GEAR_INERTIA, GEAR_MASS,
};

/// World positions (m), pitch (rad) and their time derivatives. Sprocket
/// centers and velocities are in left, right order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M113Chassis {
    pub position: Vec3,
    pub velocity: Vec3,
    pub pitch: f64,
    pub speed: f64,
    pub gear_positions: [Vec3; 2],
    pub gear_velocities: [Vec3; 2],
}

/// Both single-pin chains and independent shafts. As in [M113Track], the
/// shoes have no idler, road wheel or suspension support. The chassis and
/// gears can now translate, and pitch changes both bearing velocities.
/// All paired inputs are ordered left then right.
#[derive(Clone, Debug)]
pub struct M113TrackPair {
    tracks: [M113Track; 2],
    chassis: M113Chassis,
}

impl M113TrackPair {
    /// Stationary chassis and chains with initial gear angles and speeds about +Y.
    pub fn new(angles: [f64; 2], speeds: [f64; 2]) -> Option<Self> {
        let tracks = [
            M113Track::new(true, angles[0], speeds[0])?,
            M113Track::new(false, angles[1], speeds[1])?,
        ];
        let chassis = M113Chassis {
            position: CHASSIS_COM,
            velocity: Vec3::ZERO,
            pitch: 0.,
            speed: 0.,
            gear_positions: [tracks[0].mount, tracks[1].mount],
            gear_velocities: [Vec3::ZERO; 2],
        };
        Some(Self { tracks, chassis })
    }

    pub fn chassis(&self) -> &M113Chassis {
        &self.chassis
    }

    pub fn tracks(&self) -> [&TrackState; 2] {
        [&self.tracks[0].state, &self.tracks[1].state]
    }

    /// Sample one belt for side 0 (left) or 1 (right), in the current pose.
    pub fn belt_loads(&self, side: usize, dt: f64, belt: TrackBelt) -> Option<Vec<ShoeLoad>> {
        self.tracks.get(side)?.belt_loads(dt, belt)
    }

    /// Advance without external shoe loads. Gravity acts on all masses.
    pub fn step(&mut self, dt: f64, shafts: [f64; 2], gravity: Vec3) -> Option<&M113Chassis> {
        self.integrate(dt, shafts, gravity, [None, None])
    }

    /// Advance with two shaft torques about -Y, gravity and per-shoe terrain
    /// loads. Failure leaves both chains and the chassis unchanged.
    pub fn step_loaded(
        &mut self,
        dt: f64,
        shafts: [f64; 2],
        gravity: Vec3,
        loads: [&[ShoeLoad]; 2],
    ) -> Option<&M113Chassis> {
        self.integrate(dt, shafts, gravity, loads.map(Some))
    }

    fn integrate(
        &mut self,
        dt: f64,
        shafts: [f64; 2],
        gravity: Vec3,
        loads: [Option<&[ShoeLoad]>; 2],
    ) -> Option<&M113Chassis> {
        let mut chassis = self.chassis;
        let advance = |k: usize| {
            self.tracks[k].advance(dt, shafts[k], gravity, loads[k], chassis.gear_velocities[k])
        };
        let mut states = [advance(0)?, advance(1)?];
        chassis.solve_bearings(dt, gravity, &mut states)?;
        for (k, (track, state)) in self.tracks.iter_mut().zip(states).enumerate() {
            track.mount = chassis.gear_positions[k];
            track.state = state;
        }
        self.chassis = chassis;
        Some(&self.chassis)
    }
}

impl M113Chassis {
    fn solve_bearings(
        &mut self,
        dt: f64,
        gravity: Vec3,
        states: &mut [TrackState; 2],
    ) -> Option<()> {
        let rotation = Quat::from_axis_angle(Vec3::Y, self.pitch);
        self.velocity += gravity * dt;
        let mut rhs = [0.; 4];
        let mut pitch = [0.; 4];
        let mut spin = [0.; 4];
        for (k, gear) in states.iter().enumerate() {
            self.gear_velocities[k] += (gravity + gear.gear_force / GEAR_MASS) * dt;
            let center = self.gear_positions[k];
            let arm = rotation.rotate(Vec3::Y * center.y - CHASSIS_COM);
            let gap = self.position + arm - center;
            // ChLinkLockRevolute differentiates the position gap in the
            // rotating frame of the gear (marker 2). Project both axes back
            // into world XZ before assembling the joint rows.
            for (d, axis) in [Vec3::X, Vec3::Z].into_iter().enumerate() {
                let i = 2 * k + d;
                pitch[i] = axis.dot(Vec3::Y.cross(arm));
                spin[i] = -axis.dot(Vec3::Y.cross(gap));
                rhs[i] = -axis.dot(gap) / dt
                    - axis.dot(self.velocity - self.gear_velocities[k])
                    - pitch[i] * self.speed
                    - spin[i] * gear.speed;
            }
        }
        // J M^-1 J^T. Every bearing sees the same moving chassis, with the
        // gear translation and spin blocks local to its own two rows.
        let mut gram = [0.; 16];
        for i in 0..4 {
            for j in 0..4 {
                let parallel = if i % 2 == j % 2 { 1. } else { 0. };
                gram[4 * i + j] = parallel / CHASSIS_MASS + pitch[i] * pitch[j] / CHASSIS_MOMENTS.y;
                if i / 2 == j / 2 {
                    gram[4 * i + j] += parallel / GEAR_MASS + spin[i] * spin[j] / GEAR_INERTIA;
                }
            }
        }
        let lambda = Cholesky::new(&gram).ok()?.solve(&rhs).ok()?;
        for (k, gear) in states.iter_mut().enumerate() {
            let i = 2 * k;
            let impulse = Vec3::new(lambda[i], 0., lambda[i + 1]);
            self.velocity += impulse / CHASSIS_MASS;
            self.speed += (pitch[i] * impulse.x + pitch[i + 1] * impulse.z) / CHASSIS_MOMENTS.y;
            self.gear_velocities[k] -= impulse / GEAR_MASS;
            self.gear_positions[k] += self.gear_velocities[k] * dt;
            let correction = (spin[i] * impulse.x + spin[i + 1] * impulse.z) / GEAR_INERTIA;
            gear.speed += correction;
            gear.shaft_speed = -gear.speed;
            gear.angle += correction * dt;
            // Report GetReaction1 in world coordinates at the advanced pose.
            gear.chassis_force =
                Quat::from_axis_angle(Vec3::Y, dt * gear.speed).rotate(impulse / dt);
            if !self.gear_positions[k].is_finite()
                || !gear.angle.is_finite()
                || !gear.speed.is_finite()
                || !gear.chassis_force.is_finite()
            {
                return None;
            }
        }
        self.position += self.velocity * dt;
        self.pitch += self.speed * dt;
        (self.position.is_finite() && self.pitch.is_finite()).then_some(())
    }
}
