// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The physics items of `ChSystemMulticore::AddOtherPhysicsItem` that apply
//! loads and add no row: `UpdateOtherPhysics` (ChSystemMulticore.cpp:492)
//! calls `VariablesFbLoadForces` of every item before the bodies and the
//! shafts add their own loads.
//!
//! [`ShaftLoad`] holds the items that load shafts. A `ChLoadContainer` has
//! no `VariablesFbLoadForces`, so the compiled system ignores its loads
//! without a message; [`BodyLoads`] applies them, as the class documents,
//! unless `compiled_quirks` is set.
//!
//! Angles in rad, speeds in rad/s, torques in N·m, forces in N, time in s.

use super::system::RigidBody;
use crate::loads::{apply_body_loads, BodyLoad, LoadFunctions, Modulation};
use crate::physics::Body;
use crate::shaft::{converter::Converter, engine::Engine, Link, Shaft};

/// Largest number of body loads of one system.
pub const MAX_BODY_LOADS: usize = 4096;

/// An item that applies torques to shafts from their state at the start of
/// the step.
#[derive(Clone, Debug, PartialEq)]
pub enum ShaftLoad {
    /// `ChShaftsMotorLoad`: `torque` at the time of the step on `shafts[0]`
    /// and its opposite on `shafts[1]`. A constant is
    /// `ChShaftsAppliedTorque`.
    Torque {
        shafts: [usize; 2],
        torque: Modulation,
    },
    /// `ChShaftsTorsionSpring`: stiffness in N·m/rad, damping in N·m·s/rad.
    Spring {
        shafts: [usize; 2],
        stiffness: f64,
        damping: f64,
    },
    /// `ChShaftsThermalEngine`.
    Engine(Engine),
    /// `ChShaftsTorqueConverter`: impeller, turbine and stator.
    Converter(Converter),
}

impl ShaftLoad {
    /// The number of curve points that the item stores.
    pub fn points(&self) -> usize {
        match self {
            Self::Engine(e) => e.torque.len() + e.losses.len(),
            Self::Converter(c) => c.capacity.len() + c.torque_ratio.len(),
            _ => 0,
        }
    }

    /// The torque on each shaft of the item at `time`: (shaft, N·m). `None`
    /// for a shaft out of range or twice, an invalid parameter or a torque
    /// that is not finite.
    pub fn torques(&self, shafts: &[Shaft], time: f64) -> Option<Vec<(usize, f64)>> {
        let pair = |[a, b]: [usize; 2], t: f64| vec![(a, t), (b, -t)];
        let out = match self {
            Self::Torque { shafts: s, torque } => {
                if s[0] == s[1] || s.iter().any(|&i| i >= shafts.len()) {
                    return None;
                }
                pair(*s, torque.value(time)?)
            }
            &Self::Spring {
                shafts: [a, b],
                stiffness,
                damping,
            } => {
                let link = Link::TorsionLoad {
                    a,
                    b,
                    stiffness,
                    damping,
                };
                pair([a, b], link.torsion_state(shafts)?.torque)
            }
            Self::Engine(e) => pair(e.shafts, e.evaluate(shafts)?.torque),
            Self::Converter(c) => c
                .shafts
                .into_iter()
                .zip(c.evaluate(shafts)?.torques)
                .collect(),
        };
        out.iter().all(|t| t.1.is_finite()).then_some(out)
    }
}

/// The body loads of a `ChLoadContainer` (`ChLoadBodyForce`,
/// `ChLoadBodyTorque`, `ChLoadBodyBodyTorque`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BodyLoads(Vec<BodyLoad>);

// The body as the load reads it: pose and fixed flag.
fn posed(body: &RigidBody) -> Option<Body> {
    let mut out = Body::new(body.mass(), body.position()).ok()?;
    out.orientation = body.rotation();
    out.fixed = body.fixed();
    Some(out)
}

fn loaded(load: &BodyLoad, bodies: &[RigidBody]) -> Option<(BodyLoad, Vec<Body>)> {
    // The load with its bodies alone, numbered 0 and 1.
    let mut local = *load;
    let mut list = vec![posed(bodies.get(load.body)?)?];
    local.body = 0;
    if let Some(other) = load.reaction {
        if other == load.body {
            return None;
        }
        list.push(posed(bodies.get(other)?)?);
        local.reaction = Some(1);
    }
    Some((local, list))
}

impl BodyLoads {
    pub fn list(&self) -> &[BodyLoad] {
        &self.0
    }

    /// `ChLoadContainer::Add`: the index of the load, or `None` with nothing
    /// added for more than [`MAX_BODY_LOADS`] loads or a load that
    /// [`BodyLoad::valid`] refuses on `bodies`.
    pub fn add(&mut self, load: BodyLoad, bodies: &[RigidBody]) -> Option<usize> {
        let (local, list) = loaded(&load, bodies)?;
        if self.0.len() >= MAX_BODY_LOADS || !local.valid(&list) {
            return None;
        }
        self.0.push(load);
        Some(self.0.len() - 1)
    }

    /// Add the impulses of the loads at `time` over `dt` to `hf`, six values
    /// per body: force in world axes, torque in body axes. `None` for a load
    /// that is not finite; `hf` is then incomplete.
    pub fn apply(&self, bodies: &[RigidBody], time: f64, dt: f64, hf: &mut [f64]) -> Option<()> {
        for load in &self.0 {
            let (local, mut list) = loaded(load, bodies)?;
            apply_body_loads(&[local], &LoadFunctions::new(), &mut list, time)?;
            for (index, body) in [Some(load.body), load.reaction]
                .into_iter()
                .flatten()
                .zip(&list)
            {
                let (force, torque) = body.accumulated_loads();
                let torque = body.frame().rotation.conjugate().rotate(torque);
                let six = [force.x, force.y, force.z, torque.x, torque.y, torque.z];
                for (h, f) in hf.get_mut(6 * index..6 * index + 6)?.iter_mut().zip(six) {
                    *h += f * dt;
                }
            }
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::shafts::{ShaftSet, MAX_CURVE_POINTS};
    use super::*;
    use crate::math::{Quat, Vec3};

    fn body(x: f64) -> RigidBody {
        let h = std::f64::consts::FRAC_1_SQRT_2;
        // The X axis of the body along the world Y axis.
        RigidBody::new(
            1.,
            Vec3::new(1., 1., 1.),
            Vec3::ZERO,
            Vec3::X * x,
            Quat::new(h, 0., 0., h),
        )
        .unwrap()
    }

    fn load(vector: Vec3, reaction: Option<usize>, point: Option<Vec3>) -> BodyLoad {
        BodyLoad {
            body: 1,
            vector,
            local: false,
            point,
            point_local: false,
            reaction,
            modulation: Modulation::Ramp {
                intercept: 1.,
                slope: 2.,
            },
            compiled_frame: None,
        }
    }

    #[test]
    fn body_loads_enter_as_world_force_and_body_torque() {
        let bodies = [body(0.), body(1.)];
        let mut loads = BodyLoads::default();
        // Force (0, 0, 4) N at (1, 2, 0), lever (0, 2, 0): world torque
        // (8, 0, 0), which is (0, -8, 0) in the axes of the body. Doubled
        // at 0.5 s and times the step 0.25 s.
        let force = load(Vec3::Z * 4., None, Some(Vec3::new(1., 2., 0.)));
        assert_eq!(loads.add(force, &bodies), Some(0));
        let mut hf = [0.; 12];
        loads.apply(&bodies, 0.5, 0.25, &mut hf).unwrap();
        let expected = [0., 0., 0., 0., 0., 0., 0., 0., 2., 0., -4., 0.];
        for (a, b) in hf.iter().zip(expected) {
            assert!((a - b).abs() < 1e-14, "{hf:?}");
        }
        // A torque pair turns the two bodies in opposite directions.
        let mut loads = BodyLoads::default();
        assert_eq!(loads.add(load(Vec3::X, Some(0), None), &bodies), Some(0));
        let mut hf = [0.; 12];
        loads.apply(&bodies, 0., 1., &mut hf).unwrap();
        let expected = [0., 0., 0., 0., 1., 0., 0., 0., 0., 0., -1., 0.];
        for (a, b) in hf.iter().zip(expected) {
            assert!((a - b).abs() < 1e-14, "{hf:?}");
        }
    }

    #[test]
    fn invalid_body_loads_are_refused_unchanged() {
        let bodies = [body(0.), body(1.)];
        let mut loads = BodyLoads::default();
        let bad = [
            BodyLoad {
                body: 2,
                ..load(Vec3::X, None, None)
            },
            load(Vec3::X, Some(1), None),
            load(Vec3::X, Some(2), None),
            load(Vec3::X * f64::NAN, None, None),
            load(Vec3::X, Some(0), Some(Vec3::ZERO)),
        ];
        for l in bad {
            assert_eq!(loads.add(l, &bodies), None, "{l:?}");
        }
        assert!(loads.list().is_empty());
        for _ in 0..MAX_BODY_LOADS {
            assert!(loads.add(load(Vec3::X, None, None), &bodies).is_some());
        }
        assert_eq!(loads.add(load(Vec3::X, None, None), &bodies), None);
    }

    #[test]
    fn invalid_shaft_loads_are_refused_unchanged() {
        let mut set = ShaftSet::default();
        for _ in 0..3 {
            set.add_shaft(Shaft::default());
        }
        let torque = |shafts, t| ShaftLoad::Torque {
            shafts,
            torque: Modulation::Constant(t),
        };
        let spring = |stiffness, damping| ShaftLoad::Spring {
            shafts: [0, 1],
            stiffness,
            damping,
        };
        let engine = |points: usize| {
            let mut e = Engine::new([0, 1]);
            assert!(e.set_torque_curve((0..points).map(|i| [i as f64, 1.]).collect()));
            ShaftLoad::Engine(e)
        };
        for bad in [
            torque([0, 0], 1.),
            torque([0, 3], 1.),
            torque([0, 1], f64::NAN),
            spring(-1., 0.),
            spring(1., f64::INFINITY),
            ShaftLoad::Engine(Engine::new([0, 3])),
            ShaftLoad::Converter(Converter::new([0, 1, 1])),
            engine(MAX_CURVE_POINTS + 1),
        ] {
            assert_eq!(set.add_load(bad), None);
        }
        assert!(set.loads().is_empty());
        assert_eq!(set.add_load(engine(MAX_CURVE_POINTS)), Some(0));
        assert_eq!(set.add_load(engine(1)), None);
        assert_eq!(set.add_load(spring(1., 1.)), Some(1));
    }
}
