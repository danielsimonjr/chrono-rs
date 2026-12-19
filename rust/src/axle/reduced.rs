//! Reduced double wishbone using the five distance constraints per side
//! of ChDoubleWishboneReduced. Both control arms and the tie rod are massless.
use super::{connect, mirror, Mount};
use crate::{
    coupled::Couplings,
    joints::{Joint, Mode},
    math::{Quat, Vec3},
    physics::{Spring, System},
    shaft::checkpoint::Train,
};

mod json;
pub use json::{Arm, ReducedSpec, Shock, Upright};

/// Component IDs in left, right order. Save these alongside a checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReducedAxle {
    pub spindles: [usize; 2],
    /// Revolute joint IDs for simple brakes.
    pub hubs: [usize; 2],
    pub shafts: [usize; 2],
    pub couplings: [usize; 2],
    /// Brake support bodies for shaft brakes.
    pub uprights: [usize; 2],
    /// Linear spring IDs for [System::spring_state].
    pub shocks: [usize; 2],
    /// Upper front/back, lower front/back, then tie rod on each side.
    pub rods: [[usize; 5]; 2],
    /// Initial separation of spindle centers in metres.
    pub track: f64,
}

impl ReducedSpec {
    /// Mount the suspension at a chassis-local offset and supply the initial
    /// wheel spins relative to the chassis in rad/s. The inboard tie rod
    /// anchors follow the optional steering link, or the chassis by default.
    /// Invalid inputs leave all three systems unchanged.
    #[allow(clippy::too_many_arguments)]
    pub fn install(
        self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
    ) -> Option<ReducedAxle> {
        if !self.valid() || !location.is_finite() || !spin.into_iter().all(f64::is_finite) {
            return None;
        }
        let base = world.body(chassis)?;
        base.validate().ok()?;
        let tie_mount = steering.unwrap_or(chassis);
        world.body(tie_mount)?.validate().ok()?;
        let mount = Mount {
            base,
            location,
            spindle: self.spindle,
            axle_inertia: self.axle_inertia,
        };
        let mut trial = world.clone();
        let mut add_side = |side: f64, speed: f64| {
            let local = |point| location + mirror(point, side);
            let u = self.upright;
            let upright =
                trial.add_body(mount.component(u.mass, u.inertia, mirror(u.com, side))?);
            // Positive camber and toe rotate the left spindle by negative
            // angles. The upright starts parallel to the chassis.
            let orientation = base.frame().rotation
                * Quat::from_axis_angle(Vec3::Z, -side * self.toe)
                * Quat::from_axis_angle(Vec3::X, -side * self.camber);
            let hub = mount.add_hub(&mut trial, upright, side, orientation, speed)?;
            let mut rod = |support, inboard, outboard| {
                let a = base.point_to_world(local(inboard));
                let b = base.point_to_world(local(outboard));
                let joint = Joint::distance_at(
                    support,
                    upright,
                    a,
                    b,
                    (a - b).norm(),
                    Mode::Rod,
                    trial.bodies(),
                )?;
                let id = trial.joints.len();
                trial.joints.push(joint);
                Some(id)
            };
            let rods = [
                rod(chassis, self.upper.front, self.upper.upright)?,
                rod(chassis, self.upper.back, self.upper.upright)?,
                rod(chassis, self.lower.front, self.lower.upright)?,
                rod(chassis, self.lower.back, self.lower.upright)?,
                rod(tie_mount, self.tierod[0], self.tierod[1])?,
            ];
            let s = self.shock;
            let shock = trial.spring_count();
            trial
                .add_link(Spring {
                    a: chassis,
                    b: upright,
                    local_a: local(s.chassis),
                    local_b: mirror(s.upright - u.com, side),
                    rest_length: s.rest_length,
                    stiffness: s.stiffness,
                    damping: s.damping,
                })
                .ok()?;
            if trial.spring_state(shock)?.length == 0. {
                return None;
            }
            Some((hub, upright, shock, rods))
        };

        let sides = [add_side(1., spin[0])?, add_side(-1., spin[1])?];
        let hubs = sides.map(|s| s.0);
        *world = trial;
        let (shafts, couplings) = connect(hubs, train, couplings);
        Some(ReducedAxle {
            spindles: hubs.map(|h| h.spindle),
            hubs: hubs.map(|h| h.joint),
            shafts,
            couplings,
            uprights: sides.map(|s| s.1),
            shocks: sides.map(|s| s.2),
            rods: sides.map(|s| s.3),
            track: 2. * self.spindle.com.y,
        })
    }
}
