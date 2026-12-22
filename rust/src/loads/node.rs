//! The node-to-node loads of `src/chrono/physics/ChLoadsNodeXYZ.h`: ChLoadNodeXYZNodeXYZSpring,
//! ChLoadNodeXYZNodeXYZBushing and the force of ChLoadNodeXYZForceAbs. Each evaluates `ComputeForce` for the position
//! and velocity of node A relative to node B, in m and m/s, and `ComputeQ` puts the force in N on node A and its
//! opposite on node B. The forces are applied at the start of a step; the Jacobians of the C++ stiff loads (numerical,
//! and off by default for these classes) are not formed.
use super::Modulation;
use crate::math::Vec3;

/// `ChVector3::GetNormalized`: `v · (1 / |v|)`, or +X for a length below the smallest normal double
/// (`ChVector3.h:885-895`). Coincident nodes therefore push along world +X.
fn normalized(v: Vec3) -> Vec3 {
    let length = v.norm_squared().sqrt();
    if length < f64::MIN_POSITIVE {
        Vec3::X
    } else {
        v * (1. / length)
    }
}

/// ChLoadNodeXYZNodeXYZSpring: a linear spring and damper along the line from node B to node A.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodeSpring {
    /// `K`, in N/m.
    pub stiffness: f64,
    /// `R`, in N·s/m.
    pub damping: f64,
    /// `d0`, in m.
    pub rest_length: f64,
}

impl NodeSpring {
    /// `ComputeForce`: `(-K (|r| - d0) - R (v · r̂)) r̂` on node A, for `r` = A − B and `v` its rate. Rejects
    /// coefficients or inputs that are not finite, and a negative stiffness, damping or rest length.
    pub fn force(self, relative_position: Vec3, relative_velocity: Vec3) -> Option<Vec3> {
        let NodeSpring {
            stiffness,
            damping,
            rest_length,
        } = self;
        if ![stiffness, damping, rest_length]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.)
            || !relative_position.is_finite()
            || !relative_velocity.is_finite()
        {
            return None;
        }
        let direction = normalized(relative_position);
        let extension = relative_position.norm_squared().sqrt() - rest_length;
        let rate = relative_velocity.dot(direction);
        let force = direction * (-stiffness * extension - damping * rate);
        force.is_finite().then_some(force)
    }
}

/// ChLoadNodeXYZNodeXYZBushing: per world axis, a force of the relative displacement minus a linear damping.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NodeBushing {
    /// `SetFunctionForceX`, `Y` and `Z`: the force in N as a function of the displacement in m (the argument
    /// of each law is the displacement, not the time). The C++ default is the constant 0.
    pub force: [Modulation; 3],
    /// `SetDamping`, in N·s/m per axis. The C++ default is zero.
    pub damping: Vec3,
}

impl Default for NodeBushing {
    fn default() -> Self {
        Self {
            force: [Modulation::Constant(0.); 3],
            damping: Vec3::ZERO,
        }
    }
}

impl NodeBushing {
    /// `ComputeForce`: `f_i(r_i) - R_i v_i` on node A for each axis. Rejects inputs or results that are not finite.
    pub fn force(&self, relative_position: Vec3, relative_velocity: Vec3) -> Option<Vec3> {
        if !self.damping.is_finite() || !relative_velocity.is_finite() {
            return None;
        }
        let axis = |i: usize, x: f64, v: f64, r: f64| Some(self.force[i].value(x)? - r * v);
        let (p, v, r) = (relative_position, relative_velocity, self.damping);
        let force = Vec3::new(
            axis(0, p.x, v.x, r.x)?,
            axis(1, p.y, v.y, r.y)?,
            axis(2, p.z, v.z, r.z)?,
        );
        force.is_finite().then_some(force)
    }
}

/// `ChLoadNodeXYZNodeXYZ::ComputeQ`: the loads `[f, -f]` on nodes A and B for the force `f` of `ComputeForce`.
pub fn node_pair_loads(force: Vec3) -> [Vec3; 2] {
    [force, -force]
}

/// `ChLoadNodeXYZForceAbs::GetForce` after `Update(time)`: the base force in N times the modulation at `time` s.
pub fn node_force(base: Vec3, modulation: Modulation, time: f64) -> Option<Vec3> {
    let force = base * modulation.value(time)?;
    force.is_finite().then_some(force)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spring_and_bushing_closed_form() {
        let spring = NodeSpring {
            stiffness: 100.,
            damping: 2.,
            rest_length: 1.,
        };
        // |r| = 3: extension 2, rate 1.5 along x: (-200 - 3) on +x.
        let f = spring
            .force(Vec3::new(3., 0., 0.), Vec3::new(1.5, 7., 0.))
            .unwrap();
        assert!((f - Vec3::new(-203., 0., 0.)).norm() < 1e-12);
        // Coincident nodes push along +X with K d0.
        assert_eq!(
            spring.force(Vec3::ZERO, Vec3::ZERO),
            Some(Vec3::new(100., 0., 0.))
        );
        assert!(NodeSpring {
            stiffness: -1.,
            ..spring
        }
        .force(Vec3::X, Vec3::ZERO)
        .is_none());
        let bushing = NodeBushing {
            force: [
                Modulation::Ramp {
                    intercept: 1.,
                    slope: -10.,
                },
                Modulation::Constant(0.),
                Modulation::Constant(5.),
            ],
            damping: Vec3::new(1., 2., 3.),
        };
        let f = bushing
            .force(Vec3::new(0.5, 9., 1.), Vec3::new(1., 1., -1.))
            .unwrap();
        assert!((f - Vec3::new(-5., -2., 8.)).norm() < 1e-12);
        assert_eq!(node_pair_loads(f), [f, -f]);
        assert!(bushing
            .force(Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO)
            .is_none());
    }
}
