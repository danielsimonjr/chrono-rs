//! The loads of a system as its last update left them ([crate::physics::CompiledQuirks::cached_loads]).
//!
//! `ChSystem::Update` evaluates the loads of a `ChLoadContainer` (`Q`, and `K`, `R` and `M` of a stiff load), and the
//! step reads these stored values. `ChTimestepperEulerImplicitLinearized::OnAdvance` updates in `StateScatter` at the end
//! of a step, before `StateScatterAcceleration` (ChTimestepperImplicit.cpp:593-594), and the next step updates again only
//! when the system is out of date (ChSystem.cpp:1662-1672). A setter called between two steps therefore acts one step
//! late, and a load that reads the acceleration of a body takes that of the step before.
use super::{
    body::{apply_scaled_loads, load_scales},
    hydrodynamics::apply_hydrodynamics,
    step::apply_updated_loads,
    BodyLoad, Bushing,
};
use crate::{
    math::{Quat, Vec3},
    physics::{Body, System},
    quaternion_rate::QuaternionRate,
};

#[derive(Clone, Debug)]
pub(crate) struct HeldLoads {
    time: f64,
    /// The item counts at the update; None once the system is out of date.
    pub items: Option<[usize; 9]>,
    /// The bodies at the update, with the accelerations of the step before it.
    bodies: Vec<Body>,
    loads: Vec<BodyLoad>,
    /// The scale of each load at the update: a function that changes afterwards acts from the next update on.
    scales: Vec<Option<f64>>,
    bushings: Vec<Bushing>,
    /// Keep the law and the unwrapped turn count from the same update as the bodies.
    pub torsion: Vec<crate::links::Link>,
    /// The second derivative of the quaternion of each body, which `ChFrameMoving` keeps between the scatters.
    rates: Vec<Quat>,
}

impl HeldLoads {
    /// Whether the step at `time` of a system with these item counts reads the held loads.
    pub fn current(&self, time: f64, items: [usize; 9]) -> bool {
        self.time == time && self.items == Some(items)
    }

    /// The bodies at which the stiff loads give their matrices.
    pub fn bodies(&self) -> &[Body] {
        &self.bodies
    }

    /// The bushings at the update.
    pub fn bushings(&self) -> &[Bushing] {
        &self.bushings
    }

    /// Add the held `Q` of the body loads, the bushings and the `custom` loads to the free bodies of `next`: the world
    /// force, and the torque in body axes as the coordinates of a `ChBody` take it. The trial plastic offset of
    /// each bushing goes to `plastic`.
    pub fn apply(
        &self,
        custom: &[super::SystemLoad],
        next: &mut [Body],
        plastic: &mut Vec<Vec3>,
    ) -> Option<()> {
        let mut work = self.bodies.clone();
        apply_scaled_loads(&self.loads, &self.scales, &mut work)?;
        for mount in &self.bushings {
            plastic.push(mount.apply(&mut work)?);
        }
        apply_updated_loads(custom, &mut work)?;
        for (from, to) in work.iter().zip(&mut *next).filter(|(_, to)| !to.fixed) {
            let (force, torque) = from.accumulated_loads();
            let turn = to.orientation * from.orientation.conjugate();
            to.apply_force(force);
            to.apply_torque(turn.rotate(torque));
        }
        // ChLoadHydrodynamics::IntLoadResidual_F reads the bodies when the step asks for it.
        apply_hydrodynamics(custom, next)
    }
}

impl System {
    /// Hold the loads at the end of a step from `old`, the bodies at its start. None for a state without finite rates.
    pub(crate) fn hold_loads(&self, old: &[Body], items: [usize; 9]) -> Option<HeldLoads> {
        let rate = |b: &Body| {
            QuaternionRate::from_parent(
                b.orientation.normalized(),
                b.angular_velocity,
                b.angular_acceleration,
            )
            .map(QuaternionRate::dt2)
        };
        let mut bodies = Vec::with_capacity(old.len());
        for (id, (body, old)) in self.bodies().iter().zip(old).enumerate() {
            let mut body = body.clone();
            body.clear_loads();
            body.orientation = body.orientation.normalized();
            if !body.is_removed() {
                // The rate that the last scatter stored. A body that never moved in a step holds zero: the setters of the
                // angular velocity leave the second derivative.
                let stored = match &self.held_loads {
                    Some(held) if held.time < self.time() => held.rates.get(id).copied(),
                    _ if old.angular_acceleration == Vec3::ZERO => None,
                    _ => Some(rate(old)?),
                };
                let qdd = stored.unwrap_or(Quat::new(0., 0., 0., 0.));
                let local = (body.orientation.conjugate() * qdd).vector() * 2.;
                body.acceleration = old.acceleration;
                body.angular_acceleration = body.orientation.rotate(local);
            }
            bodies.push(body);
        }
        let zero = Quat::new(0., 0., 0., 0.);
        let rates = self
            .bodies()
            .iter()
            .map(|b| if b.is_removed() { Some(zero) } else { rate(b) })
            .collect::<Option<_>>()?;
        Some(HeldLoads {
            time: self.time(),
            items: Some(items),
            bodies,
            loads: self.loads.clone(),
            scales: load_scales(&self.loads, &self.load_functions, self.time()),
            bushings: self.bushings.clone(),
            torsion: self.torsion.clone(),
            rates,
        })
    }
}
