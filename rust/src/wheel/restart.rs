//! The state of a force-element tire that a restart from another program needs: the internal states of
//! ChForceElementTire (`GetInternalStates`, the bristle deflections of ChTMeasyTire) and the force and moment of its
//! last `Advance` (`m_tireforce`, as `ReportTireForceLocal` gives it), which the next `ChWheel::Synchronize` applies in
//! the contact frame of that synchronization when the force lag is on ([System::set_tire_force_lag]).
use super::Tire;
use crate::{math::Vec3, physics::System};

/// The restart state of a TMeasy or handling tire.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TireLagState {
    /// Longitudinal and lateral bristle deflections in m.
    pub bristles: [f64; 2],
    /// Force (N) and moment (N·m) of the last Advance in contact axes (forward, lateral, normal), which the next step
    /// applies; None when the tire applies the loads of the step itself.
    pub lagged: Option<[Vec3; 2]>,
}

impl System {
    /// The [TireLagState] of a TMeasy or handling tire; None for another tire, a bare rim or an invalid handle.
    pub fn tire_lag_state(&self, id: usize) -> Option<TireLagState> {
        match self.wheels.get(id)?.tire.as_ref()? {
            Tire::TMeasy(_, old) | Tire::Handling(_, old) => Some(TireLagState {
                bristles: old.bristles,
                lagged: old.lagged,
            }),
            _ => None,
        }
    }

    /// Replace the [TireLagState] of a TMeasy or handling tire, as ChForceElementTire::SetInternalStates and the
    /// force of an `Advance` in another program. The lag stays as [System::set_tire_force_lag] set it: `lagged` must be
    /// Some exactly when it is on. None, with the tire unchanged, for another tire, an invalid handle, a value that is
    /// not finite or a `lagged` that does not match the lag.
    pub fn set_tire_lag_state(&mut self, id: usize, state: TireLagState) -> Option<()> {
        let finite = state.bristles.iter().all(|v| v.is_finite())
            && state
                .lagged
                .is_none_or(|[f, m]| f.is_finite() && m.is_finite());
        match self.wheels.get_mut(id)?.tire.as_mut()? {
            Tire::TMeasy(_, old) | Tire::Handling(_, old)
                if finite && old.lagged.is_some() == state.lagged.is_some() =>
            {
                old.bristles = state.bristles;
                old.lagged = state.lagged;
                Some(())
            }
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        physics::Body,
        wheel::{TMeasyModel, WheelSpec},
    };

    fn world() -> (System, usize) {
        let mut world = System::new(-9.81 * Vec3::Z);
        let spindle = world.add_body(Body::new(80., 0.45 * Vec3::Z).unwrap());
        let spec = WheelSpec::from_json(include_str!(
            "../../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json"
        ))
        .unwrap();
        let tire = TMeasyModel::from_json(include_str!(
            "../../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json"
        ))
        .unwrap();
        let id = world.add_tmeasy_wheel(spindle, spec, 0., tire).unwrap();
        (world, id)
    }

    #[test]
    fn the_lag_state_round_trips_and_bad_states_change_nothing() {
        let (mut world, id) = world();
        assert_eq!(world.tire_lag_state(id), Some(TireLagState::default()));
        let loads = [Vec3::new(10., -20., 3000.), Vec3::new(0.5, -30., 2.)];
        let lagged = TireLagState {
            bristles: [1e-4, -2e-4],
            lagged: Some(loads),
        };
        // Without the lag a lagged load is refused, and with it a state without one.
        assert_eq!(world.set_tire_lag_state(id, lagged), None);
        assert!(world.set_tire_force_lag(id, true));
        let before = world.tire_lag_state(id);
        for bad in [
            TireLagState {
                lagged: None,
                ..lagged
            },
            TireLagState {
                bristles: [f64::NAN, 0.],
                ..lagged
            },
            TireLagState {
                lagged: Some([Vec3::new(f64::INFINITY, 0., 0.), Vec3::ZERO]),
                ..lagged
            },
        ] {
            assert_eq!(world.set_tire_lag_state(id, bad), None);
            assert_eq!(world.tire_lag_state(id), before);
        }
        assert_eq!(world.set_tire_lag_state(usize::MAX, lagged), None);
        assert_eq!(world.set_tire_lag_state(id, lagged), Some(()));
        assert_eq!(world.tire_lag_state(id), Some(lagged));
        assert_eq!(world.tmeasy_bristles(id), Some(lagged.bristles));
        // The lagged loads act in the next step: the spindle with its wheel feels the normal load of 3000 N at once.
        let mut fresh = world.clone();
        assert!(fresh
            .set_tire_lag_state(
                id,
                TireLagState {
                    lagged: Some([Vec3::ZERO; 2]),
                    ..lagged
                }
            )
            .is_some());
        world.step(1e-3).unwrap();
        fresh.step(1e-3).unwrap();
        let rise = world.bodies()[0].velocity.z - fresh.bodies()[0].velocity.z;
        let expected = 3000. * 1e-3 / world.bodies()[0].mass();
        assert!(
            (rise - expected).abs() < 0.05 * expected,
            "{rise} {expected}"
        );
    }
}
