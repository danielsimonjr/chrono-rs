//! ChLinkTSDA with a force functor and an ODE in the steps of a system.
use super::{Body, Error, SpringLink, SpringState, System};
use crate::{
    joints::LockBodyState,
    links::tsda::LinkTsda,
    math::{Quat, Vec3},
};

// The states of the two bodies as ChLinkTSDA reads them: the stored speeds of a fixed or asleep body too.
fn ends(s: &SpringLink, bodies: &[Body], stored: &[Body], q: [Quat; 2]) -> [LockBodyState; 2] {
    let ids = [s.geometry.a, s.geometry.b];
    [0, 1].map(|i| {
        let moving = if bodies[ids[i]].is_active() {
            &bodies[ids[i]]
        } else {
            &stored[ids[i]]
        };
        LockBodyState {
            position: bodies[ids[i]].position,
            rotation: q[i],
            velocity: moving.velocity,
            angular_velocity: q[i].conjugate().rotate(moving.angular_velocity),
            acceleration: Vec3::ZERO,
            angular_acceleration: Vec3::ZERO,
        }
    })
}

fn updated(
    s: &SpringLink,
    bodies: &[Body],
    stored: &[Body],
    q: [Quat; 2],
    time: f64,
) -> Option<LinkTsda> {
    let mut link = s.ode.clone()?;
    link.update(time, &ends(s, bodies, stored, q))?;
    Some(link)
}

/// [SpringLink::evaluate]; a force that is not finite is NaN.
pub(super) fn evaluate(
    s: &SpringLink,
    bodies: &[Body],
    stored: &[Body],
    q: [Quat; 2],
    time: f64,
) -> (SpringState, [Vec3; 2], Vec3) {
    let Some(link) = updated(s, bodies, stored, q, time) else {
        let state = SpringState {
            force: f64::NAN,
            ..Default::default()
        };
        return (state, [Vec3::ZERO; 2], Vec3::ZERO);
    };
    let state = SpringState {
        length: link.length(),
        velocity: link.velocity(),
        force: link.force(),
    };
    let points = link.points_abs();
    (state, points, (points[1] - points[0]).normalized())
}

/// [SpringLink::apply]: the generalized force of the link, as `ChLinkTSDA::IntLoadResidual_F` loads it.
pub(super) fn apply(
    s: &SpringLink,
    bodies: &mut [Body],
    stored: &[Body],
    q: [Quat; 2],
    time: f64,
    held: Option<&[Body]>,
) -> Option<LinkTsda> {
    let link = updated(s, held.unwrap_or(bodies), stored, q, time)?;
    let load = link.generalized_force();
    for (i, id) in [s.geometry.a, s.geometry.b].into_iter().enumerate() {
        let at = |k: usize| Vec3::new(load[6 * i + k], load[6 * i + k + 1], load[6 * i + k + 2]);
        bodies[id].apply_force(at(0));
        let torque = bodies[id].orientation.rotate(at(3));
        bodies[id].apply_torque(torque);
    }
    Some(link)
}

/// The states after a step of `dt`: `y + dt f(t, y)`, the solution of the unit mass that ChLinkTSDA gives them.
pub(super) fn advanced(mut link: LinkTsda, dt: f64) -> Option<LinkTsda> {
    let rates = link.state_gather_acceleration();
    let next: Vec<f64> = (link.states().iter().zip(rates))
        .map(|(y, rate)| y + dt * rate)
        .collect();
    link.set_states(&next).then_some(link)
}

impl SpringLink {
    pub(super) fn num_states(&self) -> usize {
        self.ode.as_ref().map_or(0, LinkTsda::num_states)
    }
}

impl System {
    /// Give the spring `id` the force functor and the ODE of `link`, as `RegisterForceFunctor` and `RegisterODE`: they
    /// replace its force law, stiffness and damping, and [Self::step] advances the states. The spring keeps its bodies,
    /// anchors and rest length; `link` gives its linear law when it has no functor. Refused, with the system unchanged:
    /// an unknown or removed spring, a stiff, disabled or broken link, states without an ODE, and a force or a rate that
    /// is not finite now.
    ///
    /// Such a system steps with EULER_IMPLICIT_LINEARIZED only. [Self::save_checkpoint] holds the states;
    /// [Self::checkpoint] returns None and [Self::state_gather] an error.
    pub fn set_spring_ode(&mut self, id: usize, link: LinkTsda) -> Result<(), Error> {
        let (Some(spring), false) = (
            self.springs.get(id),
            self.removed_links.springs.contains(&id),
        ) else {
            return Err(Error::InvalidSpring);
        };
        if link.stiff() || !link.is_active() {
            return Err(Error::InvalidSpring);
        }
        let mut next = spring.clone();
        let mut link = link;
        let g = &next.geometry;
        let q = [g.a, g.b].map(|i| self.bodies[i].orientation.normalized());
        let bodies = ends(&next, &self.bodies, &self.bodies, q);
        if !link.set_rest_length(g.rest_length)
            || !link.initialize(&bodies, true, [g.local_a, g.local_b])
            || link.update(self.time, &bodies).is_none()
        {
            return Err(Error::InvalidSpring);
        }
        next.ode = Some(link);
        self.springs[id] = next;
        self.force_update();
        Ok(())
    }

    /// `ChLinkTSDA::GetStates` of the spring `id`: None without a link of [Self::set_spring_ode].
    pub fn spring_states(&self, id: usize) -> Option<&[f64]> {
        Some(self.springs.get(id)?.ode.as_ref()?.states())
    }

    /// `ChLinkTSDA::SetStates`. Refused, unchanged, for a spring without states, another count and a value that is not
    /// finite.
    pub fn set_spring_states(&mut self, id: usize, states: &[f64]) -> Result<(), Error> {
        let link = self.springs.get_mut(id).and_then(|s| s.ode.as_mut());
        let set = link.is_some_and(|l| l.num_states() != 0 && l.set_states(states));
        set.then_some(()).ok_or(Error::InvalidSpring)
    }

    pub(super) fn has_spring_ode(&self) -> bool {
        self.springs.iter().any(|s| s.ode.is_some())
    }

    // The state vectors of the rigid bodies have no place for the states of an ODE.
    pub(super) fn refuse_spring_ode(&self) -> Result<(), Error> {
        (!self.has_spring_ode())
            .then_some(())
            .ok_or(Error::InvalidSpring)
    }

    /// The states and their rates of each spring with an ODE, at the current state.
    pub(super) fn spring_ode_states(&self) -> Option<Vec<(Vec<f64>, Vec<f64>)>> {
        let springs = self.springs.iter().filter(|s| s.num_states() != 0);
        springs
            .map(|s| {
                let q =
                    [s.geometry.a, s.geometry.b].map(|i| self.bodies[i].orientation.normalized());
                let link = updated(s, &self.bodies, &self.bodies, q, self.time)?;
                Some((
                    link.states().to_vec(),
                    link.state_gather_acceleration().to_vec(),
                ))
            })
            .collect()
    }

    /// Set the states of every spring, one after the other. None for another count.
    pub(super) fn set_all_spring_states(&mut self, mut states: &[f64]) -> Option<()> {
        for spring in &mut self.springs {
            if let Some(link) = &mut spring.ode {
                let (own, rest) = states.split_at_checked(link.num_states())?;
                link.set_states(own).then_some(())?;
                states = rest;
            }
        }
        states.is_empty().then_some(())
    }
}
